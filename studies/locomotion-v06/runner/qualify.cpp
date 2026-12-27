#include "src/Host.h"
#include <iostream>
int main(int argc,char**argv){
    if(argc!=5)return 2;
    bool one=std::string(argv[4])!="four";
    int i;
    while(std::cin>>i){
        auto name="/"+std::to_string(i);
        auto path=std::string(argv[1])+name;
        auto p=one?host::one(path).expand():host::read(path);
        auto out=std::string(argv[3])+name;
        tw::Qualification test(p);
        auto front=host::fetch(std::string(argv[2])+"/front"+name);
        auto back=host::fetch(std::string(argv[2])+"/back"+name);
        test.record(front,1);test.record(back,-1);
        tw::Profile approved;
        bool valid=test.publish(approved);
        tw::Features f={};
        if(valid){
            f.compose(host::evidence(std::string(argv[2])+"/front"+name),host::evidence(std::string(argv[2])+"/back"+name),p.length);
            std::ofstream f(out+".bin",std::ios::binary);
            f.write((const char*)&approved,one?4:16);f.close();
            auto q=one?host::one(out).expand():host::read(out);
            if(std::memcmp(&p,&q,sizeof p))throw std::runtime_error("changed approval");
        }
        std::cout<<i<<","<<front.passed(1)<<","<<back.passed(-1)<<","<<valid;for(auto v:f.q)std::cout<<","<<v;std::cout<<"\n";
    }
}
