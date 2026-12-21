// ============================================================================
//  pipe_cylinder_node.cpp —— 圆柱（管道）检测 + 多目标跟踪（ROS1 / Noetic）
//
//  流程：
//    点云 → 去 NaN → 体素降采样 → ROI 裁剪 → [累积 N 帧]
//         → 去水平面 → 欧式聚类 → 每个聚类做圆柱 RANSAC
//         → 迭代精修（PCA 定轴 + 投影平面圆拟合 + 重算内点）
//         → 几何校验（内点率 / 弧长覆盖 / 长度 / 残差 / 半径 / 轴向先验）
//         → 多目标跟踪 → 发布 Marker / Pose / 参数数组
//
//  相比第一版的关键改进：
//    1. 用 SampleConsensusModelCylinder 直接拟合圆柱面，得到真实半径（不是"宽度统计"）；
//    2. 多帧累积，解决细管单帧点太稀的问题；
//    3. 弧长覆盖率 + 残差 + 半径一致性校验，能滤掉栏杆、桌边、横梁等假目标；
//    4. 全参数化 + 参数外置 yaml。
//
//  坐标约定：输出在雷达坐标系（frame_id 取自输入点云）。若雷达装在移动平台上，
//            累积的前提是"场景相对静止"；平台上线需先接里程计做去畸变与坐标变换。
// ============================================================================

#include <ros/ros.h>

#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseArray.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Int32MultiArray.h>
#include <std_msgs/Float32MultiArray.h>

#include <pcl_conversions/pcl_conversions.h>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/search/kdtree.h>
#include <pcl/features/normal_3d.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_cylinder.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/PointIndices.h>
#include <pcl/common/centroid.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <cstdint>
#include <deque>
#include <exception>
#include <limits>
#include <string>
#include <unordered_set>
#include <vector>
#include "tracker.hpp"
#include <fstream>
#include <locale>

using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;

static const double kPi = 3.14159265358979323846;


// ============================================================================
//  参数
// ============================================================================
struct Params
{
    // 输入
    std::string cloud_topic = "/livox/lidar";

    // ROI（雷达坐标系，单位 m）
    double x_min = -0.5;
    double x_max = 6.0;
    double y_min = -3.0;
    double y_max = 3.0;
    double z_min = -0.5;
    double z_max = 3.5;

    // 单帧降采样
    double voxel_leaf = 0.005;
    // 给 rviz 看的"稀一点"的点云（软件渲染下大点云会把 rviz 拖崩）
    double viz_voxel = 0.02;

    // 多帧累积（场景静止时使用）
    bool enable_accumulation = true;
    int accumulate_frames = 30;        // 10 Hz 下 30 帧 ≈ 3 s
    int detect_every_n_frames = 3;     // 每 3 帧跑一次检测，省 CPU
    double accumulate_voxel = 0.004;

    // 去水平面
    bool remove_planes = true;
    int max_planes = 2;
    double plane_distance_threshold = 0.04;
    double plane_angle_tolerance_deg = 12.0;
    int plane_min_inliers = 150;
    int plane_max_iterations = 200;

    // 欧式聚类
    double cluster_tolerance = 0.03;
    int min_cluster_size = 20;
    int max_cluster_size = 20000;

    // 圆柱 RANSAC
    double cylinder_distance_threshold = 0.012;
    double radius_min = 0.020;         // 直径 5~10 cm 对应的半径范围
    double radius_max = 0.060;
    // 法向估计半径：圆柱模型靠法向确定轴向，必须给。
    // 留 0 表示自动取 max(0.3 * radius_min, 3 * voxel_leaf)。
    double normal_radius = 0.0;
    int cylinder_max_iterations = 1500;
    int max_cylinders_per_cluster = 2;

    // 精修
    int refine_iterations = 3;
    double refine_tolerance = 0.010;

    // 几何校验
    int min_inlier_points = 25;
    double min_inlier_ratio = 0.45;
    double min_coverage_deg = 60.0;
    double min_length = 0.25;
    double min_aspect_ratio = 3.0;
    double max_rms = 0.015;

    // 轴向先验（水管≈水平；关闭后任何方向都接受）
    bool enforce_horizontal_axis = true;
    double max_axis_tilt_deg = 25.0;

    // 跟踪
    double max_association_distance = 0.40;
    double min_axis_alignment = 0.85;
    double position_alpha = 0.60;
    double axis_alpha = 0.50;
    double radius_alpha = 0.40;
    int min_hits_to_publish = 2;
    int max_missed_frames = 8;
    double track_timeout_sec = 1.0;
};

static Params P;


// ============================================================================
//  数据结构
// ============================================================================
struct Cylinder
{
    bool valid = false;
    Eigen::Vector3f axis_point = Eigen::Vector3f::Zero();  // 轴上一点
    Eigen::Vector3f axis = Eigen::Vector3f::UnitX();       // 单位轴向量
    float radius = 0.0f;
    float length = 0.0f;
    float coverage_deg = 0.0f;
    float rms = 0.0f;
    float inlier_ratio = 0.0f;
    int inlier_count = 0;
    CloudT::Ptr inliers{new CloudT};
};

struct Track
{
    int id = -1;
    Eigen::Vector3f center = Eigen::Vector3f::Zero();
    Eigen::Vector3f axis = Eigen::Vector3f::UnitX();
    float radius = 0.0f;
    float length = 0.0f;
    int hits = 0;
    int missed = 0;
    bool observed_this_cycle = false;
};

static std::vector<Track> g_tracks;

static std::deque<CloudT::Ptr> g_buffer;      // 多帧累积缓冲
static int g_frame_counter = 0;


// ============================================================================
//  ROS 发布者
// ============================================================================
static ros::Publisher pub_accumulated;
static ros::Publisher pub_viz;
static ros::Publisher pub_no_planes;
static ros::Publisher pub_cylinder_points;
static ros::Publisher pub_markers;
static ros::Publisher pub_poses;
static ros::Publisher pub_ids;
static ros::Publisher pub_radii;
static ros::Publisher pub_lengths;
static ros::Publisher pub_status;
static ros::Publisher pub_detected;
static ros::Publisher pub_count;


// ============================================================================
//  工具函数
// ============================================================================
static Eigen::Vector3f principalAxis(const CloudT& cloud, const Eigen::Vector3f& centroid)
{
    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (const auto& p : cloud.points)
    {
        const Eigen::Vector3f d(p.x - centroid.x(), p.y - centroid.y(), p.z - centroid.z());
        cov += d * d.transpose();
    }
    if (cloud.size() > 1)
    {
        cov /= static_cast<float>(cloud.size());
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
    if (es.info() != Eigen::Success)
    {
        return Eigen::Vector3f::UnitX();
    }
    // 最大特征值对应的特征向量 = 细长结构的主方向（圆柱面点集的主方向即轴向）
    Eigen::Vector3f axis = es.eigenvectors().col(2).normalized();
    if (!axis.allFinite() || axis.norm() < 1e-6f)
    {
        return Eigen::Vector3f::UnitX();
    }
    // 统一符号，避免跟踪时轴向翻转
    Eigen::Index idx = 0;
    axis.cwiseAbs().maxCoeff(&idx);
    if (axis[idx] < 0.0f)
    {
        axis = -axis;
    }
    return axis;
}

// Kasa 线性拟合给初值 + 高斯牛顿精化（投影平面内的二维圆拟合）
static bool fitCircle2D(const std::vector<double>& x, const std::vector<double>& y,
                        double& cx, double& cy, double& r)
{
    const size_t n = x.size();
    if (n < 8)
    {
        return false;
    }

    Eigen::MatrixXd A(n, 3);
    Eigen::VectorXd b(n);
    for (size_t i = 0; i < n; ++i)
    {
        A(i, 0) = 2.0 * x[i];
        A(i, 1) = 2.0 * y[i];
        A(i, 2) = 1.0;
        b(i) = x[i] * x[i] + y[i] * y[i];
    }

    const Eigen::Vector3d sol = A.colPivHouseholderQr().solve(b);
    cx = sol(0);
    cy = sol(1);
    const double c = sol(2);
    r = std::sqrt(std::max(c + cx * cx + cy * cy, 1e-12));
    if (!std::isfinite(r) || r <= 0.0)
    {
        return false;
    }

    for (int iter = 0; iter < 8; ++iter)
    {
        Eigen::MatrixXd J(n, 3);
        Eigen::VectorXd res(n);
        for (size_t i = 0; i < n; ++i)
        {
            const double dx = x[i] - cx;
            const double dy = y[i] - cy;
            double d = std::sqrt(dx * dx + dy * dy);
            if (d < 1e-12)
            {
                d = 1e-12;
            }
            res(i) = d - r;
            J(i, 0) = -dx / d;
            J(i, 1) = -dy / d;
            J(i, 2) = -1.0;
        }
        const Eigen::Vector3d dp = J.colPivHouseholderQr().solve(-res);
        if (!dp.allFinite())
        {
            break;
        }
        cx += dp(0);
        cy += dp(1);
        r += dp(2);
        if (std::abs(dp(2)) < 1e-9 && dp.head<2>().norm() < 1e-9)
        {
            break;
        }
    }

    return std::isfinite(r) && r > 0.0;
}

// 点到圆柱面的有符号径向偏差 |‖径向‖ - r|
static inline double radialError(const Eigen::Vector3f& p,
                                 const Eigen::Vector3f& axis_point,
                                 const Eigen::Vector3f& axis,
                                 double r)
{
    const Eigen::Vector3f d = p - axis_point;
    const Eigen::Vector3f radial = d - axis * axis.dot(d);
    return std::abs(static_cast<double>(radial.norm()) - r);
}

static void computeMetrics(Cylinder& cyl, const CloudT& cluster, CloudT& outside)
{
    const Eigen::Vector3f axis = cyl.axis;

    // 与轴垂直的两个基向量
    Eigen::Vector3f tmp = (std::abs(axis.x()) > 0.9f) ? Eigen::Vector3f::UnitY()
                                                      : Eigen::Vector3f::UnitX();
    Eigen::Vector3f e1 = axis.cross(tmp);
    if (e1.norm() < 1e-6f)
    {
        e1 = axis.cross(Eigen::Vector3f::UnitZ());
    }
    e1.normalize();
    const Eigen::Vector3f e2 = axis.cross(e1);

    cyl.inliers->clear();
    outside.clear();
    for (const auto& p : cluster.points)
    {
        const Eigen::Vector3f v(p.x, p.y, p.z);
        if (radialError(v, cyl.axis_point, axis, cyl.radius) < P.refine_tolerance)
        {
            cyl.inliers->push_back(p);
        }
        else
        {
            outside.push_back(p);
        }
    }

    cyl.inlier_count = static_cast<int>(cyl.inliers->size());
    cyl.inlier_ratio = cluster.empty()
        ? 0.0f
        : static_cast<float>(cyl.inlier_count) / static_cast<float>(cluster.size());

    if (cyl.inlier_count < 3)
    {
        cyl.coverage_deg = 0.0f;
        cyl.length = 0.0f;
        cyl.rms = 0.0f;
        return;
    }

    // 轴向长度 + 半径残差 + 圆周覆盖
    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
    for (const auto& p : cyl.inliers->points)
    {
        centroid += Eigen::Vector3f(p.x, p.y, p.z);
    }
    centroid /= static_cast<float>(cyl.inlier_count);

    float t_min = std::numeric_limits<float>::max();
    float t_max = -std::numeric_limits<float>::max();
    double sq_sum = 0.0;
    std::vector<float> angles;
    angles.reserve(cyl.inliers->size());

    // 用内点的圆心（投影平面）来算角度
    double cxm = 0.0;
    double cym = 0.0;
    std::vector<double> xs;
    std::vector<double> ys;
    xs.reserve(cyl.inliers->size());
    ys.reserve(cyl.inliers->size());
    for (const auto& p : cyl.inliers->points)
    {
        const Eigen::Vector3f v(p.x, p.y, p.z);
        const Eigen::Vector3f d = v - cyl.axis_point;
        xs.push_back(static_cast<double>(d.dot(e1)));
        ys.push_back(static_cast<double>(d.dot(e2)));
    }
    double r_fit = cyl.radius;
    if (fitCircle2D(xs, ys, cxm, cym, r_fit))
    {
        // 用精修后的圆心/半径更新圆柱表示
        cyl.radius = static_cast<float>(r_fit);
        cyl.axis_point = cyl.axis_point + e1 * static_cast<float>(cxm)
                                       + e2 * static_cast<float>(cym);
    }

    for (const auto& p : cyl.inliers->points)
    {
        const Eigen::Vector3f v(p.x, p.y, p.z);
        const Eigen::Vector3f d = v - cyl.axis_point;
        const float t = axis.dot(d);
        t_min = std::min(t_min, t);
        t_max = std::max(t_max, t);

        const Eigen::Vector3f radial = d - axis * t;
        const double rho = static_cast<double>(radial.norm());
        sq_sum += (rho - static_cast<double>(cyl.radius)) * (rho - static_cast<double>(cyl.radius));

        const double ax = static_cast<double>(radial.dot(e1));
        const double ay = static_cast<double>(radial.dot(e2));
        angles.push_back(static_cast<float>(std::atan2(ay, ax)));
    }

    cyl.length = t_max - t_min;

    // 把轴上的参考点移到轴段中点：这样 axis_point 就是"这段管子的中心"，
    // 沿轴的任意性被消除，跟踪时的位置才稳定。
    cyl.axis_point = cyl.axis_point + axis * (0.5f * (t_min + t_max));

    cyl.rms = static_cast<float>(std::sqrt(sq_sum / static_cast<double>(cyl.inlier_count)));

    std::sort(angles.begin(), angles.end());
    float max_gap = static_cast<float>(2.0 * kPi);
    if (angles.size() >= 3)
    {
        max_gap = 0.0f;
        for (size_t i = 0; i < angles.size(); ++i)
        {
            const float a0 = angles[i];
            const float a1 = (i + 1 < angles.size()) ? angles[i + 1]
                                                     : angles[0] + static_cast<float>(2.0 * kPi);
            max_gap = std::max(max_gap, a1 - a0);
        }
    }
    cyl.coverage_deg = static_cast<float>(360.0 - max_gap * 180.0 / kPi);
}

static bool validateCylinder(const Cylinder& cyl, std::string& reason)
{
    if (cyl.inlier_count < P.min_inlier_points)
    {
        reason = "inlier_points";
        return false;
    }
    if (cyl.inlier_ratio < P.min_inlier_ratio)
    {
        reason = "inlier_ratio";
        return false;
    }
    if (cyl.radius < P.radius_min || cyl.radius > P.radius_max)
    {
        reason = "radius_range";
        return false;
    }
    if (cyl.coverage_deg < P.min_coverage_deg)
    {
        reason = "coverage";
        return false;
    }
    if (cyl.length < P.min_length)
    {
        reason = "length";
        return false;
    }
    if (cyl.rms > P.max_rms)
    {
        reason = "rms";
        return false;
    }
    const float aspect = cyl.length / std::max(2.0f * cyl.radius, 0.005f);
    if (aspect < P.min_aspect_ratio)
    {
        reason = "aspect";
        return false;
    }
    if (P.enforce_horizontal_axis)
    {
        const double tilt_deg = std::asin(std::min(1.0, std::abs(static_cast<double>(cyl.axis.z()))))
                                * 180.0 / kPi;
        if (tilt_deg > P.max_axis_tilt_deg)
        {
            reason = "axis_tilt";
            return false;
        }
    }
    reason.clear();
    return true;
}


// ============================================================================
//  预处理
// ============================================================================
static CloudT::Ptr cropROI(const CloudT& input)
{
    CloudT::Ptr x_cloud(new CloudT);
    CloudT::Ptr y_cloud(new CloudT);
    CloudT::Ptr out(new CloudT);

    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(input.makeShared());
    pass.setFilterFieldName("x");
    pass.setFilterLimits(static_cast<float>(P.x_min), static_cast<float>(P.x_max));
    pass.filter(*x_cloud);

    pass.setInputCloud(x_cloud);
    pass.setFilterFieldName("y");
    pass.setFilterLimits(static_cast<float>(P.y_min), static_cast<float>(P.y_max));
    pass.filter(*y_cloud);

    pass.setInputCloud(y_cloud);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(static_cast<float>(P.z_min), static_cast<float>(P.z_max));
    pass.filter(*out);

    return out;
}

static CloudT::Ptr downsample(const CloudT& input, double leaf)
{
    CloudT::Ptr out(new CloudT);
    if (input.empty() || leaf <= 0.0)
    {
        return out;
    }

    // 自己实现体素去重（哈希索引），不用 pcl::VoxelGrid：
    // VoxelGrid 用整数索引，ROI 体积大 + 体素小时会 "Integer indices would overflow"，
    // 然后静默返回未降采样的点云。
    const double inv = 1.0 / leaf;
    const std::int64_t kMask = (static_cast<std::int64_t>(1) << 21) - 1;   // 每轴 ±2^21 个体素
    std::unordered_set<std::int64_t> seen;
    seen.reserve(input.size() * 2);

    for (const auto& p : input.points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
        {
            continue;
        }
        const std::int64_t ix = static_cast<std::int64_t>(std::floor(p.x * inv)) & kMask;
        const std::int64_t iy = static_cast<std::int64_t>(std::floor(p.y * inv)) & kMask;
        const std::int64_t iz = static_cast<std::int64_t>(std::floor(p.z * inv)) & kMask;
        const std::int64_t key = (ix << 42) | (iy << 21) | iz;
        if (seen.insert(key).second)
        {
            out->push_back(p);
        }
    }

    out->width = static_cast<std::uint32_t>(out->size());
    out->height = 1;
    out->is_dense = true;
    return out;
}

static CloudT::Ptr removeHorizontalPlanes(const CloudT& input, int& removed_count)
{
    removed_count = 0;
    CloudT::Ptr remaining(new CloudT(input));

    for (int i = 0; i < P.max_planes; ++i)
    {
        if (static_cast<int>(remaining->size()) < P.plane_min_inliers)
        {
            break;
        }

        pcl::SACSegmentation<PointT> seg;
        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setAxis(Eigen::Vector3f(0.0f, 0.0f, 1.0f));
        seg.setEpsAngle(static_cast<float>(P.plane_angle_tolerance_deg * kPi / 180.0));
        seg.setDistanceThreshold(static_cast<float>(P.plane_distance_threshold));
        seg.setMaxIterations(std::max(50, P.plane_max_iterations));
        seg.setInputCloud(remaining);

        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coeff(new pcl::ModelCoefficients);
        seg.segment(*inliers, *coeff);

        if (static_cast<int>(inliers->indices.size()) < P.plane_min_inliers)
        {
            break;
        }

        CloudT::Ptr next(new CloudT);
        pcl::ExtractIndices<PointT> extract;
        extract.setInputCloud(remaining);
        extract.setIndices(inliers);
        extract.setNegative(true);
        extract.filter(*next);

        removed_count += static_cast<int>(inliers->indices.size());
        ROS_INFO("removed horizontal plane %d: %zu points, remaining=%zu",
                 i + 1, inliers->indices.size(), next->size());

        if (next->size() >= remaining->size())
        {
            break;
        }
        remaining = next;
    }
    return remaining;
}


// ============================================================================
//  圆柱检测
// ============================================================================
// 逐簇估计法向。SampleConsensusModelCylinder 用两个采样点的法向叉乘来确定轴向，
// 所以必须提供法向（这也是 PCL 官方 cylinder 例子里 setInputNormals 的原因）。
static pcl::PointCloud<pcl::Normal>::Ptr estimateNormals(const CloudT& cloud, double radius)
{
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    if (cloud.empty())
    {
        return normals;
    }
    pcl::NormalEstimation<PointT, pcl::Normal> ne;
    ne.setInputCloud(cloud.makeShared());
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    ne.setSearchMethod(tree);
    ne.setRadiusSearch(std::max(radius, 1e-3));
    ne.compute(*normals);
    return normals;
}


static void detectCylindersInCluster(const CloudT& cluster, std::vector<Cylinder>& out)
{
    CloudT::Ptr remaining(new CloudT(cluster));

    for (int k = 0; k < P.max_cylinders_per_cluster; ++k)
    {
        if (static_cast<int>(remaining->size()) < P.min_inlier_points)
        {
            break;
        }

        // ---- 0) 法向（每轮重算，因为 remaining 在变小）----
        const double normal_radius = (P.normal_radius > 0.0)
            ? P.normal_radius
            : std::max(0.3 * P.radius_min, 3.0 * P.voxel_leaf);
        pcl::PointCloud<pcl::Normal>::Ptr normals = estimateNormals(*remaining, normal_radius);

        // ---- 1) 圆柱 RANSAC ----
        // 直接用 SampleConsensusModelCylinder + RandomSampleConsensus，
        // 不走 SACSegmentation 的模型枚举分派（那条路在本机 PCL 上会报
        // "No valid model given!"）。
        pcl::SampleConsensusModelCylinder<PointT, pcl::Normal>::Ptr cyl_model(
            new pcl::SampleConsensusModelCylinder<PointT, pcl::Normal>(remaining));
        cyl_model->setRadiusLimits(P.radius_min, P.radius_max);
        cyl_model->setInputNormals(normals);

        pcl::RandomSampleConsensus<PointT> ransac(cyl_model);
        // 距离阈值设在 SAC（RANSAC）对象上；PCL 1.10 的签名只有一个参数
        ransac.setDistanceThreshold(P.cylinder_distance_threshold);
        ransac.setMaxIterations(P.cylinder_max_iterations);
        ransac.setProbability(0.99);

        bool ransac_ok = false;
        try
        {
            ransac_ok = ransac.computeModel();
        }
        catch (const std::exception& e)
        {
            ROS_WARN("cylinder RANSAC exception: %s", e.what());
            break;
        }
        if (!ransac_ok)
        {
            break;
        }

        std::vector<int> inlier_indices;
        ransac.getInliers(inlier_indices);

        Eigen::VectorXf coeff;
        ransac.getModelCoefficients(coeff);

        if (static_cast<int>(inlier_indices.size()) < P.min_inlier_points ||
            coeff.size() < 7)
        {
            break;
        }

        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        inliers->indices = inlier_indices;

        CloudT::Ptr inlier_cloud(new CloudT);
        CloudT::Ptr next_remaining(new CloudT);
        {
            pcl::ExtractIndices<PointT> extract;
            extract.setInputCloud(remaining);
            extract.setIndices(inliers);
            extract.setNegative(false);
            extract.filter(*inlier_cloud);
            extract.setNegative(true);
            extract.filter(*next_remaining);
        }

        Cylinder cyl;
        cyl.valid = false;
        // 系数含义：[轴上一点 xyz, 轴方向 xyz, 半径]
        cyl.axis_point = Eigen::Vector3f(coeff[0], coeff[1], coeff[2]);
        cyl.axis = Eigen::Vector3f(coeff[3], coeff[4], coeff[5]).normalized();
        cyl.radius = coeff[6];

        // ---- 2) 迭代精修：PCA 定轴 + 投影平面圆拟合 + 重算内点 ----
        CloudT::Ptr current(new CloudT(*inlier_cloud));
        for (int it = 0; it < P.refine_iterations; ++it)
        {
            Eigen::Vector4f c4;
            if (pcl::compute3DCentroid(*current, c4) != 0)
            {
                const Eigen::Vector3f centroid(c4.x(), c4.y(), c4.z());
                const Eigen::Vector3f axis = principalAxis(*current, centroid);
                // 用当前轴把点投到垂直平面，做圆拟合
                Eigen::Vector3f tmp = (std::abs(axis.x()) > 0.9f) ? Eigen::Vector3f::UnitY()
                                                                  : Eigen::Vector3f::UnitX();
                Eigen::Vector3f e1 = axis.cross(tmp);
                if (e1.norm() < 1e-6f)
                {
                    e1 = axis.cross(Eigen::Vector3f::UnitZ());
                }
                e1.normalize();
                const Eigen::Vector3f e2 = axis.cross(e1);

                std::vector<double> xs;
                std::vector<double> ys;
                xs.reserve(current->size());
                ys.reserve(current->size());
                for (const auto& p : current->points)
                {
                    const Eigen::Vector3f d(p.x - centroid.x(), p.y - centroid.y(), p.z - centroid.z());
                    xs.push_back(static_cast<double>(d.dot(e1)));
                    ys.push_back(static_cast<double>(d.dot(e2)));
                }
                double cx = 0.0;
                double cy = 0.0;
                double r = static_cast<double>(cyl.radius);
                if (fitCircle2D(xs, ys, cx, cy, r))
                {
                    cyl.axis = axis;
                    cyl.radius = static_cast<float>(r);
                    cyl.axis_point = centroid + e1 * static_cast<float>(cx) + e2 * static_cast<float>(cy);
                }
            }

            // 在聚类全体点上按新模型重算内点
            CloudT::Ptr refined(new CloudT);
            for (const auto& p : remaining->points)
            {
                const Eigen::Vector3f v(p.x, p.y, p.z);
                if (radialError(v, cyl.axis_point, cyl.axis, cyl.radius) < P.refine_tolerance)
                {
                    refined->push_back(p);
                }
            }
            if (refined->size() < 10)
            {
                break;
            }
            current = refined;
        }

        // ---- 3) 指标与校验 ----
        CloudT::Ptr outside(new CloudT);
        computeMetrics(cyl, *remaining, *outside);
        std::string reason;
        cyl.valid = validateCylinder(cyl, reason);

        char suffix[48] = "";
        if (!cyl.valid)
        {
            std::snprintf(suffix, sizeof(suffix), "  [%s]", reason.c_str());
        }

        ROS_INFO("cluster=%zu inliers=%d ratio=%.2f radius=%.1f mm len=%.2f m "
                 "coverage=%.0f deg rms=%.1f mm c=(%.2f,%.2f,%.2f) "
                 "a=(%+.2f,%+.2f,%+.2f) -> %s%s",
                 cluster.size(), cyl.inlier_count, cyl.inlier_ratio, cyl.radius * 1000.0f,
                 cyl.length, cyl.coverage_deg, cyl.rms * 1000.0f,
                 cyl.axis_point.x(), cyl.axis_point.y(), cyl.axis_point.z(),
                 cyl.axis.x(), cyl.axis.y(), cyl.axis.z(),
                 cyl.valid ? "ACCEPT" : "reject", suffix);

        if (cyl.valid)
        {
            out.push_back(cyl);
        }

        // 已接受模型移除精修使用的全部点。拒绝的模型只跳过原始 RANSAC 内点。
        if (cyl.valid) next_remaining = outside;
        if (next_remaining->size() >= remaining->size())
        {
            break;
        }
        remaining = next_remaining;
    }
}

static std::vector<Cylinder> detectCylinders(const CloudT& cloud)
{
    std::vector<Cylinder> result;
    if (static_cast<int>(cloud.size()) < P.min_cluster_size)
    {
        return result;
    }

    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    tree->setInputCloud(cloud.makeShared());

    std::vector<pcl::PointIndices> clusters;
    pcl::EuclideanClusterExtraction<PointT> ec;
    ec.setClusterTolerance(P.cluster_tolerance);
    ec.setMinClusterSize(P.min_cluster_size);
    ec.setMaxClusterSize(P.max_cluster_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud.makeShared());
    ec.extract(clusters);

    ROS_INFO_THROTTLE(1.0, "clusters=%zu", clusters.size());

    for (const auto& indices : clusters)
    {
        CloudT cluster;
        cluster.reserve(indices.indices.size());
        for (int idx : indices.indices)
        {
            cluster.push_back(cloud.points[static_cast<size_t>(idx)]);
        }
        detectCylindersInCluster(cluster, result);
    }
    return result;
}


// ============================================================================
//  跟踪（静态管段 + 全局一对一关联 + 指数平滑）
// ============================================================================
static std::string required_frame;
static patrol::Tracker tracker;
static std::ofstream log_file;
static void updateTracks(const std::vector<Cylinder>& dets, const std_msgs::Header& h)
{
    std::vector<patrol::Pipe> input;
    for (const auto& d : dets) {
        const auto& c=d.axis_point;
        const auto& u=d.axis;
        if (c.allFinite() && u.allFinite() && u.norm()>1e-6f &&
            d.radius>0 && d.length>0 && std::isfinite(d.radius+d.length))
            input.push_back({{c.x(),c.y(),c.z()},{u.x(),u.y(),u.z()},d.radius,d.length});
    }
    tracker.step(h.stamp.toNSec(),input);
    g_tracks.clear();
    for(const auto& t:tracker.tracks){
        Track tr;
        tr.id=t.id; tr.hits=t.hits; tr.missed=t.miss;
        tr.observed_this_cycle=(t.miss==0);
        for(int i=0;i<3;i++){tr.center[i]=t.p.c[i];tr.axis[i]=t.p.u[i];}
        tr.radius=t.p.r;tr.length=t.p.len;
        g_tracks.push_back(tr);
    }
    if(log_file.is_open()){
        try{tracker.csv(log_file,h.frame_id);}
        catch(const std::exception& e){ROS_ERROR("CSV disabled: %s",e.what());log_file.close();}
    }
}

static void publishCloud(const CloudT& cloud, const std_msgs::Header& header,
                         ros::Publisher& pub)
{
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header = header;
    pub.publish(msg);
}

static void publishResults(const std_msgs::Header& header)
{
    visualization_msgs::MarkerArray markers;

    visualization_msgs::Marker clear;
    clear.header = header;
    clear.ns = "pipe";
    clear.id = 0;
    clear.action = visualization_msgs::Marker::DELETEALL;
    markers.markers.push_back(clear);

    geometry_msgs::PoseArray poses;
    poses.header = header;

    std_msgs::Int32MultiArray ids;
    std_msgs::Int32MultiArray status;
    std_msgs::Float32MultiArray radii;
    std_msgs::Float32MultiArray lengths;

    int published = 0;
    for (const auto& tr : g_tracks)
    {
        if (tr.hits < P.min_hits_to_publish)
        {
            continue;
        }

        const float half = std::max(tr.length, 0.05f) * 0.5f;
        const Eigen::Vector3f p0 = tr.center - tr.axis * half;
        const Eigen::Vector3f p1 = tr.center + tr.axis * half;

        visualization_msgs::Marker line;
        line.header = header;
        line.ns = "pipe";
        line.id = tr.id * 10;
        line.type = visualization_msgs::Marker::LINE_LIST;
        line.action = visualization_msgs::Marker::ADD;
        line.scale.x = 0.012;
        line.color.a = 1.0f;
        line.color.r = tr.observed_this_cycle ? 0.1f : 1.0f;
        line.color.g = tr.observed_this_cycle ? 1.0f : 0.6f;
        line.color.b = 0.1f;
        line.pose.orientation.w = 1.0;
        geometry_msgs::Point a;
        a.x = p0.x(); a.y = p0.y(); a.z = p0.z();
        geometry_msgs::Point b;
        b.x = p1.x(); b.y = p1.y(); b.z = p1.z();
        line.points.push_back(a);
        line.points.push_back(b);
        markers.markers.push_back(line);

        // 实体圆柱（半透明），一眼就能看出管子的粗细和走向
        visualization_msgs::Marker tube;
        tube.header = header;
        tube.ns = "pipe";
        tube.id = tr.id * 10 + 4;
        tube.type = visualization_msgs::Marker::CYLINDER;
        tube.action = visualization_msgs::Marker::ADD;
        tube.pose.position.x = tr.center.x();
        tube.pose.position.y = tr.center.y();
        tube.pose.position.z = tr.center.z();
        {
            // rviz 的 CYLINDER 沿自身 z 轴，需要把 z 转到管道轴向
            const Eigen::Quaternionf qt =
                Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::UnitZ(), tr.axis);
            tube.pose.orientation.x = qt.x();
            tube.pose.orientation.y = qt.y();
            tube.pose.orientation.z = qt.z();
            tube.pose.orientation.w = qt.w();
        }
        tube.scale.x = 2.0f * tr.radius;
        tube.scale.y = 2.0f * tr.radius;
        tube.scale.z = std::max(tr.length, 0.05f);
        tube.color.a = 0.35f;
        tube.color.r = 0.1f;
        tube.color.g = 0.9f;
        tube.color.b = 0.3f;
        markers.markers.push_back(tube);

        // 两端的圆环，直观显示半径
        const Eigen::Vector3f tmp = (std::abs(tr.axis.x()) > 0.9f) ? Eigen::Vector3f::UnitY()
                                                                   : Eigen::Vector3f::UnitX();
        Eigen::Vector3f e1 = tr.axis.cross(tmp);
        if (e1.norm() < 1e-6f)
        {
            e1 = tr.axis.cross(Eigen::Vector3f::UnitZ());
        }
        e1.normalize();
        const Eigen::Vector3f e2 = tr.axis.cross(e1);

        for (int end = 0; end < 2; ++end)
        {
            const Eigen::Vector3f c = (end == 0) ? p0 : p1;
            visualization_msgs::Marker circle;
            circle.header = header;
            circle.ns = "pipe";
            circle.id = tr.id * 10 + 1 + end;
            circle.type = visualization_msgs::Marker::LINE_STRIP;
            circle.action = visualization_msgs::Marker::ADD;
            circle.scale.x = 0.008;
            circle.color.a = 0.9f;
            circle.color.r = 0.2f;
            circle.color.g = 0.7f;
            circle.color.b = 1.0f;
            circle.pose.orientation.w = 1.0;
            for (int s = 0; s <= 32; ++s)
            {
                const float th = static_cast<float>(2.0 * kPi * s / 32.0);
                const Eigen::Vector3f q = c + e1 * (tr.radius * std::cos(th))
                                            + e2 * (tr.radius * std::sin(th));
                geometry_msgs::Point pt;
                pt.x = q.x(); pt.y = q.y(); pt.z = q.z();
                circle.points.push_back(pt);
            }
            markers.markers.push_back(circle);
        }

        visualization_msgs::Marker text;
        text.header = header;
        text.ns = "pipe";
        text.id = tr.id * 10 + 3;
        text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
        text.action = visualization_msgs::Marker::ADD;
        text.scale.z = 0.12;
        text.color.a = 1.0f;
        text.color.r = 1.0f;
        text.color.g = 1.0f;
        text.color.b = 1.0f;
        text.pose.position.x = tr.center.x();
        text.pose.position.y = tr.center.y();
        text.pose.position.z = tr.center.z() + 0.15;
        text.pose.orientation.w = 1.0;
        char buf[96];
        std::snprintf(buf, sizeof(buf), "ID%d D=%.0fmm L=%.2fm",
                      tr.id, tr.radius * 2000.0f, tr.length);
        text.text = buf;
        markers.markers.push_back(text);

        geometry_msgs::Pose pose;
        pose.position.x = tr.center.x();
        pose.position.y = tr.center.y();
        pose.position.z = tr.center.z();
        const Eigen::Quaternionf q =
            Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::UnitX(), tr.axis);
        pose.orientation.x = q.x();
        pose.orientation.y = q.y();
        pose.orientation.z = q.z();
        pose.orientation.w = q.w();
        poses.poses.push_back(pose);

        ids.data.push_back(tr.id);
        status.data.push_back(tr.observed_this_cycle ? 1 : 0);
        radii.data.push_back(tr.radius);
        lengths.data.push_back(tr.length);
        published++;
    }

    pub_markers.publish(markers);
    pub_poses.publish(poses);
    pub_ids.publish(ids);
    pub_status.publish(status);
    pub_radii.publish(radii);
    pub_lengths.publish(lengths);

    std_msgs::Bool detected;
    detected.data = published > 0;
    pub_detected.publish(detected);

    std_msgs::Int32 count;
    count.data = published;
    pub_count.publish(count);

    ROS_INFO_THROTTLE(1.0, "published tracks=%d (active=%zu)", published, g_tracks.size());
}


// ============================================================================
//  回调
// ============================================================================
static void cloudCallback(const sensor_msgs::PointCloud2::ConstPtr& msg)
{
    std_msgs::Header header = msg->header;
    if(!required_frame.empty() && header.frame_id!=required_frame){
        ROS_ERROR_THROTTLE(1.0,"registered input frame mismatch");
        return;
    }
    static ros::Time previous;
    static std::string frame_id;
    if(header.stamp.isZero() || header.frame_id.empty()){
        ROS_WARN_THROTTLE(2.0,"missing stamp or frame"); return;
    }
    if(!previous.isZero() && (header.stamp<=previous || header.frame_id!=frame_id ||
        (header.stamp-previous).toSec()>P.track_timeout_sec)){
        tracker.reset(); g_tracks.clear(); g_buffer.clear(); g_frame_counter=0;
        ROS_WARN("reset on clock or frame discontinuity");
    }
    previous=header.stamp;frame_id=header.frame_id;

    CloudT::Ptr raw(new CloudT);
    pcl::fromROSMsg(*msg, *raw);

    CloudT::Ptr finite(new CloudT);
    std::vector<int> finite_idx;
    pcl::removeNaNFromPointCloud(*raw, *finite, finite_idx);
    if (finite->empty())
    {
        g_buffer.clear();
        updateTracks({},header);
        publishResults(header);
        return;
    }

    CloudT::Ptr frame = downsample(*finite, P.voxel_leaf);
    frame = cropROI(*frame);

    ROS_INFO_THROTTLE(2.0, "raw=%zu frame(ROI)=%zu buffer=%zu",
                      raw->size(), frame->size(), g_buffer.size());

    // ---- 累积 ----
    CloudT::Ptr working(new CloudT);
    if (P.enable_accumulation)
    {
        g_buffer.push_back(frame);
        while (static_cast<int>(g_buffer.size()) > std::max(1, P.accumulate_frames))
        {
            g_buffer.pop_front();
        }
        for (const auto& f : g_buffer)
        {
            *working += *f;
        }
        working = downsample(*working, P.accumulate_voxel);
    }
    else
    {
        working = frame;
        g_buffer.clear();
    }

    publishCloud(*working, header, pub_accumulated);

    g_frame_counter++;
    if (P.detect_every_n_frames > 1 &&
        (g_frame_counter % P.detect_every_n_frames) != 0)
    {
        return;
    }

    // 给 rviz 的稀点云（2 cm 体素，点数只有几万→几千，软件渲染也不卡）
    publishCloud(*downsample(*working, P.viz_voxel), header, pub_viz);

    // ---- 去水平面 ----
    CloudT::Ptr for_detection(new CloudT(*working));
    if (P.remove_planes)
    {
        int removed = 0;
        for_detection = removeHorizontalPlanes(*working, removed);
    }
    publishCloud(*for_detection, header, pub_no_planes);

    // ---- 检测 ----
    const std::vector<Cylinder> cylinders = detectCylinders(*for_detection);
    ROS_INFO_THROTTLE(1.0, "accepted cylinders=%zu", cylinders.size());

    CloudT all_inliers;
    for (const auto& c : cylinders)
    {
        all_inliers += *c.inliers;
    }
    publishCloud(all_inliers, header, pub_cylinder_points);

    // ---- 跟踪与发布 ----
    updateTracks(cylinders, header);
    publishResults(header);
}


// ============================================================================
//  main
// ============================================================================
int main(int argc, char** argv)
{
    ros::init(argc, argv, "pipe_cylinder_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    pnh.param<std::string>("cloud_topic", P.cloud_topic, P.cloud_topic);

    pnh.param("x_min", P.x_min, P.x_min);
    pnh.param("x_max", P.x_max, P.x_max);
    pnh.param("y_min", P.y_min, P.y_min);
    pnh.param("y_max", P.y_max, P.y_max);
    pnh.param("z_min", P.z_min, P.z_min);
    pnh.param("z_max", P.z_max, P.z_max);
    pnh.param("voxel_leaf", P.voxel_leaf, P.voxel_leaf);
    pnh.param("viz_voxel", P.viz_voxel, P.viz_voxel);

    pnh.param("enable_accumulation", P.enable_accumulation, P.enable_accumulation);
    pnh.param("accumulate_frames", P.accumulate_frames, P.accumulate_frames);
    pnh.param("detect_every_n_frames", P.detect_every_n_frames, P.detect_every_n_frames);
    pnh.param("accumulate_voxel", P.accumulate_voxel, P.accumulate_voxel);

    pnh.param("remove_planes", P.remove_planes, P.remove_planes);
    pnh.param("max_planes", P.max_planes, P.max_planes);
    pnh.param("plane_distance_threshold", P.plane_distance_threshold, P.plane_distance_threshold);
    pnh.param("plane_angle_tolerance_deg", P.plane_angle_tolerance_deg, P.plane_angle_tolerance_deg);
    pnh.param("plane_min_inliers", P.plane_min_inliers, P.plane_min_inliers);
    pnh.param("plane_max_iterations", P.plane_max_iterations, P.plane_max_iterations);

    pnh.param("cluster_tolerance", P.cluster_tolerance, P.cluster_tolerance);
    pnh.param("min_cluster_size", P.min_cluster_size, P.min_cluster_size);
    pnh.param("max_cluster_size", P.max_cluster_size, P.max_cluster_size);

    pnh.param("cylinder_distance_threshold", P.cylinder_distance_threshold, P.cylinder_distance_threshold);
    pnh.param("radius_min", P.radius_min, P.radius_min);
    pnh.param("radius_max", P.radius_max, P.radius_max);
    pnh.param("cylinder_max_iterations", P.cylinder_max_iterations, P.cylinder_max_iterations);
    pnh.param("normal_radius", P.normal_radius, P.normal_radius);
    pnh.param("max_cylinders_per_cluster", P.max_cylinders_per_cluster, P.max_cylinders_per_cluster);
    pnh.param("refine_iterations", P.refine_iterations, P.refine_iterations);
    pnh.param("refine_tolerance", P.refine_tolerance, P.refine_tolerance);

    pnh.param("min_inlier_points", P.min_inlier_points, P.min_inlier_points);
    pnh.param("min_inlier_ratio", P.min_inlier_ratio, P.min_inlier_ratio);
    pnh.param("min_coverage_deg", P.min_coverage_deg, P.min_coverage_deg);
    pnh.param("min_length", P.min_length, P.min_length);
    pnh.param("min_aspect_ratio", P.min_aspect_ratio, P.min_aspect_ratio);
    pnh.param("max_rms", P.max_rms, P.max_rms);

    pnh.param("enforce_horizontal_axis", P.enforce_horizontal_axis, P.enforce_horizontal_axis);
    pnh.param("max_axis_tilt_deg", P.max_axis_tilt_deg, P.max_axis_tilt_deg);

    pnh.param("max_association_distance", P.max_association_distance, P.max_association_distance);
    pnh.param("min_axis_alignment", P.min_axis_alignment, P.min_axis_alignment);
    pnh.param("position_alpha", P.position_alpha, P.position_alpha);
    pnh.param("axis_alpha", P.axis_alpha, P.axis_alpha);
    pnh.param("radius_alpha", P.radius_alpha, P.radius_alpha);
    pnh.param("min_hits_to_publish", P.min_hits_to_publish, P.min_hits_to_publish);
    pnh.param("max_missed_frames", P.max_missed_frames, P.max_missed_frames);
    pnh.param("track_timeout_sec", P.track_timeout_sec, P.track_timeout_sec);

    if (P.radius_min <= 0.0 || P.radius_max <= P.radius_min ||
        P.voxel_leaf <= 0.0 || P.cluster_tolerance <= 0.0 ||
        P.min_cluster_size < 1 || P.cylinder_max_iterations < 10 ||
        P.accumulate_frames < 1)
    {
        ROS_FATAL("invalid parameters: check radius_min/max, voxel_leaf, cluster_tolerance ...");
        return 1;
    }

    pnh.param<std::string>("required_frame",required_frame,std::string());
    auto& k=tracker.k;
    k.distance=P.max_association_distance; k.align=P.min_axis_alignment;
    k.pos=P.position_alpha; k.axis=P.axis_alpha; k.radius=P.radius_alpha;
    k.timeout=P.track_timeout_sec;k.missed=P.max_missed_frames;k.hits=P.min_hits_to_publish;
    pnh.param("lateral_gate_m",k.lateral,0.10);
    pnh.param("relative_radius_gate",k.relative,0.35);
    if(!(k.distance>0 && k.align>=0 && k.align<=1 && k.pos>0 && k.pos<=1 &&
         k.axis>0 && k.axis<=1 && k.radius>0 && k.radius<=1 && k.timeout>0 &&
         k.missed>=0 && k.hits>=1 && k.lateral>0 && k.relative>0)){
        ROS_FATAL("invalid tracker parameters");return 1;
    }
    std::string path;
    pnh.param<std::string>("track_csv",path,std::string());
    if(!path.empty()){
        if(std::ifstream(path).good()){ROS_FATAL("choose a new CSV path");return 1;}
        log_file.imbue(std::locale::classic());
        log_file.open(path);
        if(!log_file){ROS_FATAL("cannot open CSV");return 1;}
        log_file<<patrol::header;
    }
    pub_accumulated = nh.advertise<sensor_msgs::PointCloud2>("/pipe_detector2/accumulated", 1);
    pub_viz = nh.advertise<sensor_msgs::PointCloud2>("/pipe_detector2/viz_cloud", 1);
    pub_no_planes = nh.advertise<sensor_msgs::PointCloud2>("/pipe_detector2/no_planes", 1);
    pub_cylinder_points = nh.advertise<sensor_msgs::PointCloud2>("/pipe_detector2/cylinder_points", 1);
    pub_markers = nh.advertise<visualization_msgs::MarkerArray>("/pipe_detector2/markers", 1);
    pub_poses = nh.advertise<geometry_msgs::PoseArray>("/pipe_detector2/poses", 1);
    pub_ids = nh.advertise<std_msgs::Int32MultiArray>("/pipe_detector2/ids", 1);
    pub_radii = nh.advertise<std_msgs::Float32MultiArray>("/pipe_detector2/radii", 1);
    pub_lengths = nh.advertise<std_msgs::Float32MultiArray>("/pipe_detector2/lengths", 1);
    pub_status = nh.advertise<std_msgs::Int32MultiArray>("/pipe_detector2/status", 1);
    pub_detected = nh.advertise<std_msgs::Bool>("/pipe_detector2/detected", 1);
    pub_count = nh.advertise<std_msgs::Int32>("/pipe_detector2/count", 1);

    ros::Subscriber sub = nh.subscribe(P.cloud_topic, 1, cloudCallback);

    ROS_INFO("=====================================================");
    ROS_INFO("pipe_cylinder_node started");
    ROS_INFO("input            : %s", P.cloud_topic.c_str());
    ROS_INFO("ROI              : x[%.2f,%.2f] y[%.2f,%.2f] z[%.2f,%.2f]",
             P.x_min, P.x_max, P.y_min, P.y_max, P.z_min, P.z_max);
    ROS_INFO("accumulation     : %s, frames=%d, detect every %d frames",
             P.enable_accumulation ? "ON" : "OFF", P.accumulate_frames, P.detect_every_n_frames);
    ROS_INFO("radius limits    : %.1f ~ %.1f mm", P.radius_min * 1000.0, P.radius_max * 1000.0);
    ROS_INFO("validation       : ratio>=%.2f coverage>=%.0fdeg len>=%.2fm rms<=%.1fmm",
             P.min_inlier_ratio, P.min_coverage_deg, P.min_length, P.max_rms * 1000.0);
    ROS_INFO("horizontal axis  : %s (max tilt %.0f deg)",
             P.enforce_horizontal_axis ? "enforced" : "disabled", P.max_axis_tilt_deg);
    ROS_INFO("topics           : /pipe_detector2/{accumulated,no_planes,cylinder_points,");
    ROS_INFO("                               markers,poses,ids,radii,lengths,status,detected,count}");
    ROS_INFO("=====================================================");

    ros::spin();
    return 0;
}
