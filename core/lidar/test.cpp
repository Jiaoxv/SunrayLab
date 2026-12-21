#include "tracker.hpp"
#include <fstream>
#include <cassert>
#include <iostream>
#include <random>
#include <functional>
using namespace patrol;
Pipe pipeAt(double y,double x=0,double r=.033,double sign=1){
    return {{x,y,1.5},{sign,0,0},r,1.2};
}
int main(){
    Tracker t;
    std::ofstream out("tracks.csv");out<<header;
    auto push=[&](NS n,std::vector<Pipe> a){
        t.step(n*1000000,a);t.csv(out,"bench");
    };
    push(100,{pipeAt(0),pipeAt(.16)});
    assert(t.tracks[0].hits<t.k.hits);
    push(400,{pipeAt(.16),pipeAt(.003,.55,.033,-1)});
    assert(t.tracks.size()==2 && t.tracks[0].hits==2 && t.tracks[0].p.u[0]>.99);
    push(700,{pipeAt(.16)});
    assert(t.tracks[0].miss==1);
    push(1000,{pipeAt(.16),pipeAt(0)});
    assert(t.tracks[0].id==1 && !t.tracks[0].miss);
    push(2300,{pipeAt(.16)});
    assert(t.tracks.size()==1 && t.tracks[0].id==3);
    push(2600,{});
    assert(t.tracks.empty());
    assert(cost(pipeAt(0),pipeAt(0,0,.060),t.k)>100);
    assert(cost(pipeAt(0),pipeAt(.11),t.k)>100);
    assert(cost(pipeAt(0),pipeAt(0,2),t.k)>100);
    bool threw=false;
    try{t.step(1,{});}catch(const std::invalid_argument&){threw=true;}
    assert(threw);
    auto ans=assign({{.1,.2},{.15,1e9}},2);
    assert(ans[0]==1 && ans[1]==0);
    std::mt19937 rng(42);
    for(int trial=0;trial<500;trial++){
        int n=1+rng()%5,m=rng()%6;
        std::vector<std::vector<double>> a(n,std::vector<double>(m));
        for(auto& row:a)for(double& v:row)v=rng()%4?rng()%200/100.:1e9;
        auto ids=assign(a,m);
        double best=1e10,total=0,penalty=4.*(n+1);
        std::function<void(int,int,double)> visit=[&](int i,int mask,double val){
            if(i==n){best=std::min(best,val);return;}
            visit(i+1,mask,val+penalty);
            for(int j=0;j<m;j++)if(!(mask&(1<<j)))visit(i+1,mask|(1<<j),val+a[i][j]);
        };
        visit(0,0,0);
        int mask=0;
        for(int i=0;i<n;i++){
            int j=ids[i];if(j>=0){assert(!(mask&(1<<j)));mask|=1<<j;}
            total+=j<0?penalty:a[i][j];
        }
        assert(std::abs(total-best)<1e-7);
    }
    std::cout<<"PASS: tracking scenarios and 500 exhaustive assignment comparisons\n";
}
