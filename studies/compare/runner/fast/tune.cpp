#define TUNING
#include "main.cpp"
int main(int argc,char**argv){
    if(argc!=5)return 2;
    auto data=load(argv[1]);
    int n=atoi(argv[2]),sub=atoi(argv[3]);
    std::vector<std::pair<int,tw::Gains>> parts;
    std::ifstream in(argv[4]);int code;tw::Gains k;
    while(in>>code>>k.p>>k.d>>k.v>>k.x>>k.i>>k.act>>k.alpha>>k.lambda>>k.p0>>k.power>>k.mix)
        parts.push_back({code,k});
    std::vector<std::string> outs(n*parts.size());
    #pragma omp parallel for schedule(dynamic,4)
    for(int i=0;i<int(outs.size());++i){
        auto &arm=parts[i/n];auto &input=data.at(i%n);
        switch(arm.first){
#define RUN(mode) case mode: outs[i]=trial<mode>(input,"","",0,sub,&arm.second);break;
           RUN(11) RUN(12) RUN(13)
        }
    }
    for(auto& s:outs)std::cout<<s;
}
