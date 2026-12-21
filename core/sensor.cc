// Gazebo Classic only. This plugin has no MAVLink or physical-device output.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo/common/common.hh>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <cmath>
#include <vector>
#include <fstream>
#include <iomanip>
#include <functional>
#include <stdexcept>
#include <cstdlib>
#include <cstring>
namespace gazebo {
using Vec3=ignition::math::Vector3d;
class ClosedPatrol:public ModelPlugin{
    physics::WorldPtr world;
    physics::LinkPtr link;
    physics::RayShapePtr ray;
    event::ConnectionPtr hook;
    int fd=-1,tick=0;
    double start=-1,cmd[4]={0,0,1,0};
    bool done=false,extra=false;
    std::ofstream log;
    void wire(void* b,size_t size,bool tx){
        auto p=static_cast<char*>(b);
        while(size){
            ssize_t n=tx?send(fd,p,size,MSG_NOSIGNAL):recv(fd,p,size,0);
            if(n<=0)throw std::runtime_error("simulator IPC stalled");
            p+=n;size-=n;
        }
    }
    void beam(Vec3 origin,Vec3 end,std::vector<float>& points){
        double d=1e6;std::string name;
        ray->SetPoints(origin,end);
        ray->GetIntersection(d,name);
        auto delta=end-origin;
        if(name.empty() || !std::isfinite(d) || d<0.001 || d>delta.Length())return;
        auto hit=origin+delta*(d/delta.Length());
        points.insert(points.end(),{float(hit.X()),float(hit.Y()),float(hit.Z())});
    }
    void sense(double t,Vec3 p,Vec3 v){
        std::vector<float> scan,down;
        for(int j=0;j<720;j++){
            double angle=j*0.008726646259971648;
            Vec3 u(cos(angle),sin(angle),0);
            beam(p+u*.12,p+u*2.15,scan);
        }
        if(tick%100==0){
            Vec3 center=p-Vec3(0,0,.125);
            for(int y=-55;y<=55;y++)for(int x=-55;x<=55;x++)
                beam(center,Vec3(center.X()+x*.010,center.Y()+y*.010,-.05),down);
        }
        double header[]={t,p.X(),p.Y(),p.Z(),v.X(),v.Y(),v.Z(),double(scan.size()),double(down.size())};
        wire(header,sizeof(header),true);
        wire(scan.data(),scan.size()*sizeof(float),true);
        wire(down.data(),down.size()*sizeof(float),true);
        wire(cmd,sizeof(cmd),false);
        for(double q:cmd)if(!std::isfinite(q))throw std::runtime_error("invalid sim action");
        if(cmd[3]>0.5){log.close();done=true;std::ofstream("complete")<<t;}
    }
    void update(const common::UpdateInfo& info){
        if(done)return;
        if(start<0)start=info.simTime.Double();
        double t=info.simTime.Double()-start;
        auto p=link->WorldPose().Pos(),v=link->WorldLinearVel();
        try{
            if(extra && tick==2250){
                auto m=world->ModelByName("surprise");
                if(!m)throw std::runtime_error("no challenge obstacle");
                m->SetWorldPose(ignition::math::Pose3d(3.3,1.5,.75,0,0,0));
            }
            if(tick%5==0)log<<t<<','<<p.X()<<','<<p.Y()<<','<<p.Z()<<','<<v.X()<<','<<v.Y()<<','<<v.Z()<<'\n';
            if(tick%25==0)sense(t,p,v);
            auto cap=[](double x){return std::min(1.5,std::max(-1.5,x));};
            link->AddForce(Vec3(cap(6*(cmd[0]-v.X()))+.04*sin(t),cap(6*(cmd[1]-v.Y()))+.04*cos(1.2*t),9.8066+cap(16*(cmd[2]-p.Z())-7*v.Z())));
            ++tick;
        }catch(const std::exception& e){done=true;log.close();gzerr<<e.what()<<std::endl;}
    }
public:
    void Load(physics::ModelPtr m,sdf::ElementPtr)override{
        world=m->GetWorld();link=m->GetLink("body");
        extra=std::getenv("EXTRA_COLUMN")!=nullptr;
        ray=boost::dynamic_pointer_cast<physics::RayShape>(world->Physics()->CreateShape("ray",physics::CollisionPtr()));
        if(!ray || !link)throw std::runtime_error("missing ODE ray or body");
        fd=socket(AF_UNIX,SOCK_STREAM,0);sockaddr_un addr{};addr.sun_family=AF_UNIX;
        std::strcpy(addr.sun_path,"sim.sock");
        if(connect(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr)))throw std::runtime_error("no controller");
        timeval timeout{45,0};setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
        log.open("physics.csv");log<<std::setprecision(12)<<"time,x,y,z,vx,vy,vz\n";
        hook=event::Events::ConnectWorldUpdateBegin(std::bind(&ClosedPatrol::update,this,std::placeholders::_1));
    }
    ~ClosedPatrol()override{if(fd>=0)close(fd);}
};
GZ_REGISTER_MODEL_PLUGIN(ClosedPatrol)
}
