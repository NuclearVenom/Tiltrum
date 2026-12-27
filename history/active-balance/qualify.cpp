#include "src/Host.h"
#include <iostream>
int main(int argc,char**argv){
    if(argc!=4)return 2;
    int i;
    while(std::cin>>i){
        auto name="/"+std::to_string(i);
        auto p=host::read(std::string(argv[1])+name);
        auto out=std::string(argv[3])+name;
        tw::Qualification test(p);
        auto front=host::fetch(std::string(argv[2])+"/front"+name);
        auto back=host::fetch(std::string(argv[2])+"/back"+name);
        test.record(front,1);test.record(back,-1);
        tw::Profile approved;
        bool valid=test.publish(approved);
        if(valid){
            std::ofstream f(out+".bin",std::ios::binary);f.write((const char*)&approved,sizeof approved);f.close();
            auto q=host::read(out);
            if(std::memcmp(&p,&q,sizeof p))throw std::runtime_error("changed approval");
        }
        std::cout<<i<<","<<front.passed(1)<<","<<back.passed(-1)<<","<<valid<<"\n";
    }
}
