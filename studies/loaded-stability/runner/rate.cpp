#include "src/Capacity.h"
#include "src/Host.h"
#include <iostream>
#include <sstream>
#include <algorithm>
int main(int argc,char**argv){
    if(argc!=4)return 2;
    std::ifstream in(argv[1]);std::ofstream out(argv[3]);
    if(!in||!out)return 3;
    out<<"design,centered,shifting\n";
    std::string line;
    getline(in,line);
    while(getline(in,line)){
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream s(line);
        int id,a,b,approved;
        if(!(s>>id>>a>>b>>approved))return 4;
        if(!approved)continue;
        if(!a||!b)return 5;
        tw::Features f;
        for(auto &x:f.q)if(!(s>>x))return 6;
        if(std::string(argv[2])!="-"){
            auto p=host::one(std::string(argv[2])+"/"+std::to_string(id));
            if(!p.valid() || f.q[0]!=tw::Features::enc(1000.f*p.metres))return 7;
        }
        auto r=tw::evidence_model::infer(f);
        if(!r.valid())return 8;
        out<<id<<','<<int(r.centered)<<','<<int(r.shifting)<<'\n';
    }
}
