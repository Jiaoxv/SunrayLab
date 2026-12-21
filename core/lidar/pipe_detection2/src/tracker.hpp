#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>
#include <string>
#include <ostream>
#include <iomanip>
#include <stdexcept>
namespace patrol {
using V=std::array<double,3>;
using NS=std::int64_t;
inline double dot(V a,V b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline V mix(V a,V b,double k){
    for(int i=0;i<3;++i)a[i]+=k*(b[i]-a[i]);
    return a;
}
inline V unit(V a){
    double n=std::sqrt(dot(a,a));
    if(!(n>1e-8 && std::isfinite(n)))throw std::invalid_argument("axis");
    for(auto& x:a)x/=n;
    return a;
}
struct Pipe{V c,u; double r,len;};
struct Track{Pipe p; int id,hits,miss; NS last;};
struct Config{
    double distance=.40,align=.85,pos=.60,axis=.50,radius=.40,timeout=1.,lateral=.10,relative=.35;
    int missed=8,hits=2;
};
inline double cost(Pipe a,Pipe b,const Config& k){
    V d=b.c;
    for(int i=0;i<3;++i)d[i]-=a.c[i];
    double axial=std::abs(dot(d,a.u));
    double lateral=std::sqrt(std::max(0.,dot(d,d)-axial*axial));
    double gap=std::max(0.,axial-(a.len+b.len)*.5);
    double dr=std::abs(a.r-b.r)/std::max(a.r,b.r);
    double align=std::abs(dot(a.u,b.u));
    if(lateral>k.lateral || gap>k.distance || dr>k.relative || align<k.align)return 1e9;
    return lateral/k.lateral + gap/k.distance + .25*dr/k.relative +
           (1-align)+.1*axial/(a.len+b.len+k.distance);
}
// Rectangular Hungarian assignment. Each row may choose a dummy column.
inline std::vector<int> assign(const std::vector<std::vector<double>>& a,int m){
    int n=int(a.size()),cols=m+n;
    std::vector<double> u(n+1),v(cols+1);
    std::vector<int> p(cols+1),way(cols+1),out(n,-1);
    for(int i=1;i<=n;i++){
        p[0]=i;
        int j=0;
        std::vector<double> best(cols+1,1e15);
        std::vector<bool> used(cols+1,false);
        do{
            used[j]=true;
            int row=p[j],next=0;
            double delta=1e15;
            for(int l=1;l<=cols;l++)if(!used[l]){
                double w=(l<=m?a[row-1][l-1]:4.*(n+1))-u[row]-v[l];
                if(w<best[l]){best[l]=w;way[l]=j;}
                if(best[l]<delta){delta=best[l];next=l;}
            }
            for(int l=0;l<=cols;l++){
                if(used[l]){u[p[l]]+=delta;v[l]-=delta;}
                else best[l]-=delta;
            }
            j=next;
        }while(p[j]);
        do{int prev=way[j];p[j]=p[prev];j=prev;}while(j);
    }
    for(int j=1;j<=m;j++)if(p[j])out[p[j]-1]=j-1;
    return out;
}
struct Tracker{
    Config k;
    std::vector<Track> tracks;
    int next=1;
    NS prev=-1;
    void reset(){tracks.clear();prev=-1;}
    void step(NS now,std::vector<Pipe> ds){
        if(now<0 || now<=prev)throw std::invalid_argument("clock");
        for(auto& b:ds){
            b.u=unit(b.u);
            if(!(b.r>0 && b.len>0 && std::isfinite(b.r+b.len+dot(b.c,b.c))))
                throw std::invalid_argument("geometry");
        }
        prev=now;
        tracks.erase(std::remove_if(tracks.begin(),tracks.end(),[&](const Track& t){
            return (now-t.last)*1e-9>k.timeout;
        }),tracks.end());
        std::vector<std::vector<double>> a;
        for(auto& t:tracks){
            a.emplace_back();
            for(auto& b:ds)a.back().push_back(cost(t.p,b,k));
        }
        auto ids=assign(a,int(ds.size()));
        std::vector<bool> used(ds.size());
        for(size_t i=0;i<tracks.size();i++){
            auto& t=tracks[i];int j=ids[i];
            if(j<0){++t.miss;continue;}
            used[j]=true;
            auto b=ds[j];auto& q=t.p;
            if(dot(q.u,b.u)<0)for(auto& x:b.u)x=-x;
            q.c=mix(q.c,b.c,k.pos);q.u=unit(mix(q.u,b.u,k.axis));
            q.r+=k.radius*(b.r-q.r);q.len+=k.pos*(b.len-q.len);
            ++t.hits;t.miss=0;t.last=now;
        }
        tracks.erase(std::remove_if(tracks.begin(),tracks.end(),[&](const Track& t){
            return t.miss>k.missed || (t.miss && t.hits<k.hits);
        }),tracks.end());
        for(size_t j=0;j<ds.size();++j)if(!used[j])tracks.push_back({ds[j],next++,1,0,now});
    }
    void csv(std::ostream& os,const std::string& frame)const{
        if(frame.empty() || frame.find_first_of(",\r\n\"")!=std::string::npos)
            throw std::invalid_argument("frame");
        bool any=false;
        for(auto& t:tracks)if(t.hits>=k.hits){
            any=true;
            os<<prev<<','<<frame<<','<<t.id<<','<<(t.miss?0:1)<<std::setprecision(12);
            for(auto x:t.p.c)os<<','<<x;
            for(auto x:t.p.u)os<<','<<x;
            os<<','<<t.p.r<<','<<t.p.len<<'\n';
        }
        if(!any)os<<prev<<','<<frame<<",-1,0,,,,,,,,\n";
        os.flush();
        if(!os)throw std::runtime_error("csv write");
    }
};
constexpr const char* header="t_ns,frame,id,observed,x,y,z,ux,uy,uz,r_m,length_m\n";
}
