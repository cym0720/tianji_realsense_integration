#include "control_limits.hpp"
#include <cmath>
#include <fstream>
#include <locale>
#include <sstream>
#include <string>
namespace control {
namespace {
std::string trim(const std::string& x) {
    const std::string::size_type a=x.find_first_not_of(" \t\r\n");
    if(a==std::string::npos) return "";
    return x.substr(a,x.find_last_not_of(" \t\r\n")-a+1);
}
bool value(const std::string& text,double& result) {
    std::istringstream s(text); s.imbue(std::locale::classic()); s>>result; char extra;
    return s && std::isfinite(result) && !(s>>extra);
}
}
bool load_controller_limits(const std::string& path,int speed,int acc,JointLimits& out,std::string& error) {
    JointLimits l={}; bool seen[2][7][3]={};
    if(speed<1 || speed>100 || acc<1 || acc>100) { error="invalid speed or acceleration percentage"; return false; }
    std::ifstream f(path.c_str()); if(!f) { error="cannot open controller model configuration"; return false; }
    int arm=-1,joint=-1; std::string line;
    while(std::getline(f,line)) {
        line=trim(line); if(line.empty() || line[0]=='#' || line[0]==';') continue;
        if(line[0]=='[') {
            arm=joint=-1;
            for(int a=0;a<2;++a) for(int j=0;j<7;++j) {
                std::ostringstream section; section<<"[R.A"<<a<<".L"<<j<<".BASIC]";
                if(line==section.str()){arm=a;joint=j;}
            }
            continue;
        }
        if(arm<0) continue;
        const std::string::size_type sep=line.find('='); if(sep==std::string::npos) continue;
        const std::string key=trim(line.substr(0,sep));
        const int field=key=="LimitNeg"?0:key=="LimitPos"?1:key=="VelMax"?2:-1;
        if(field<0) continue;
        double v=0;
        if(seen[arm][joint][field] || !value(trim(line.substr(sep+1)),v)) { error="duplicate or invalid joint limit in controller model"; return false; }
        seen[arm][joint][field]=true;
        const double radians=v*3.14159265358979323846/180.0;
        if(field==0) l.lower_rad[arm][joint]=radians;
        else if(field==1) l.upper_rad[arm][joint]=radians;
        else l.max_velocity_rad_s[arm][joint]=radians*speed/100.0;
    }
    if(f.bad()) { error="error reading controller model configuration"; return false; }
    for(int a=0;a<2;++a)for(int j=0;j<7;++j)for(int k=0;k<3;++k)
        if(!seen[a][j][k]) { error="controller model is missing a joint limit or velocity"; return false; }
    l.speed_percent=speed; l.acceleration_percent=acc;
    if(!l.valid()) { error="controller model limits are invalid"; return false; }
    out=l; error.clear(); return true;
}
} // namespace control
