// Software 3D view for the board's Xvfb display. Camera looks along -Z.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
namespace {
struct V {
    float x,y,z;
    V operator+(V b)const{return {x+b.x,y+b.y,z+b.z};}
    V operator-(V b)const{return {x-b.x,y-b.y,z-b.z};}
    V operator*(float k)const{return {x*k,y*k,z*k};}
    float dot(V b)const{return x*b.x+y*b.y+z*b.z;}
    V unit()const{return *this*(1.f/std::sqrt(std::max(1e-12f,dot(*this))));}
};
struct Vertex{V pos,n;};
struct Part{
    V color;
    bool moving;
    int kind;
    int cols;
    std::vector<Vertex> mesh;
};
float power(float a,float b){return std::copysign(std::pow(std::fabs(a),b),a);}
constexpr float pi=3.14159265f;
std::vector<Part> model(){
    std::vector<Part> parts;
    V white={202,220,237},metal={77,101,126},rubber={21,33,51},led={58,232,229},gold={245,130,46};
    // Superellipsoid with independent latitude and longitude roundness.
    auto shell=[&](V center,V r,float e,float f,V color,int kind=0,bool moving=true,int axis=0,int n=16){
        Part part{color,moving,kind,2*n+1,{}};
        for(int j=0;j<=n;j++)for(int i=0;i<=2*n;i++){
            float a=pi*(float(j)/n-.5f),b=pi*i/n;
            float ca=std::max(0.f,std::cos(a)),sa=std::sin(a),cb=std::cos(b),sb=std::sin(b);
            auto vec=[&](float u,float v){
                return V{power(ca,u)*power(cb,v),power(sa,u),power(ca,u)*power(sb,v)};
            };
            V p=vec(e,f),h=vec(2-e,2-f);
            p={p.x*r.x,p.y*r.y,p.z*r.z};
            h=V{h.x/r.x,h.y/r.y,h.z/r.z}.unit();
            if(axis==1){std::swap(p.x,p.y);std::swap(h.x,h.y);}
            if(axis==2){std::swap(p.y,p.z);std::swap(h.y,h.z);}
            part.mesh.push_back({p+center,h});
        }
        parts.push_back(std::move(part));
    };
    // A fixed collar and articulated dark ball joint.
    shell({0,-1.27f,0},{.9f,.18f,.72f},.45f,1,metal,0,false);
    shell({0,-1.19f,0},{.82f,.095f,.65f},.4f,1,white,0,false);
    shell({0,-1.10f,0},{.58f,.05f,.5f},.4f,1,led,2,false);
    shell({0,-.91f,0},{.46f,.34f,.46f},.8f,1,rubber,0,false);
    shell({0,-.82f,0},{.52f,.065f,.5f},.45f,1,metal,0,false);
    // Ceramic housing and an inset glass face.
    shell({0,.04f,-.07f},{1.22f,.89f,.87f},.57f,.57f,white,0,true,0,32);
    shell({0,.04f,.475f},{1.134f,.775f,.494f},.56f,.56f,metal,0,true,0,28);
    shell({0,.04f,.525f},{1.102f,.744f,.486f},.56f,.56f,{10,22,39},1,true,0,36);
    for(float s:{-1.f,1.f}){
        shell({s*1.19f,.01f,-.05f},{.485f,.117f,.485f},.42f,1,rubber,0,true,1);
        shell({s*1.29f,.01f,-.05f},{.427f,.098f,.427f},.45f,1,white,0,true,1);
        shell({s*1.38f,.01f,-.05f},{.310f,.04f,.31f},.46f,1,metal,0,true,1);
        shell({s*1.418f,.01f,-.05f},{.241f,.019f,.241f},.45f,1,led,2,true,1);
        shell({s*1.433f,.01f,-.05f},{.18f,.025f,.18f},.7f,1,rubber,0,true,1);
        for(int j=-1;j<=1;j++)
            shell({s*.48f+j*.105f,-.08f,-.94f},{.024f,.18f,.016f},.65f,.6f,rubber);
    }
    shell({0,.922f,-.05f},{.18f,.054f,.18f},.5f,1,metal);
    shell({0,1.04f,-.05f},{.043f,.14f,.043f},.45f,1,rubber);
    shell({0,1.207f,-.05f},{.112f,.112f,.112f},1,1,gold);
    return parts;
}
struct Point{float x,y,z; V rgb,local;};
float clamp(float x){return std::clamp(x,0.f,1.f);}
int byte(float v){return int(std::clamp(v,0.f,255.f));}
V face(V c,V p,bool active){
    if(p.z<.84f)return c;
    float x=std::abs(p.x),y=p.y-.04f;
    float a=x-.389f, b=std::max(0.f,std::abs(y-.076f)-(active?.105f:.005f));
    float d=std::sqrt(a*a+b*b)-(active?.077f:.035f);
    if(active && x<.35f && y<-.105f){
        float sx=std::max(0.f,x-.155f),sy=y+.298f-2.45f*std::min(x*x,.155f*.155f);
        d=std::min(d,std::sqrt(sx*sx+sy*sy)-.024f);
    }
    float halo=std::max(0.f,1-std::max(d,0.f)*6);
    V glow=active?V{14,110,137}:V{128,70,24};
    float on=clamp(.5f-d*100);
    return (c+glow*(.58f*halo*halo))*(1-on)+(active?V{79,246,250}:V{255,177,94})*on;
}
}
extern "C" void render_head(uint32_t* pixels,int size,const float* m,int active){
    static const auto parts=model();
    std::vector<float> depth(size*size,0.f);
    std::fill(pixels,pixels+size*size,0u);
    auto rotate=[&](V v){return V{m[0]*v.x+m[1]*v.y+m[2]*v.z,
        m[3]*v.x+m[4]*v.y+m[5]*v.z,m[6]*v.x+m[7]*v.y+m[8]*v.z};};
    auto view=[](V p){return V{p.x,.993f*p.y-.118f*p.z,.118f*p.y+.993f*p.z};};
    std::vector<Point> points;
    for(const auto& part:parts){
        points.clear();
        for(auto a:part.mesh){
            V p=view(part.moving?rotate(a.pos):a.pos);
            V n=view(part.moving?rotate(a.n):a.n);
            float iz=1/(7.f-p.z),k=iz*size*2.11f;
            float key=std::max(0.f,n.dot({-.49f,.76f,.42f}));
            float spec=std::max(0.f,n.dot({-.35f,.49f,.798f}));
            float edge=std::max(0.f,n.dot({.8f,.3f,-.15f}));
            V rgb=part.color*(.62f+.47f*key+.12f*n.y);
            rgb=rgb+V{54,125,168}*(edge*edge)+V{1,1,1}*(65*std::pow(spec,28.f));
            if(part.kind==1)rgb=V{6,12,25}+V{9,20,27}*(.7f+.8f*n.y)+
                V{35,60,78}*std::pow(spec,13.f)+V{10,36,56}*(edge*edge);
            if(part.kind==2)rgb=part.color*(active?1.f:.48f);
            points.push_back({size*.5f+k*p.x,size*.485f-k*p.y,iz,rgb,a.pos});
        }
        auto triangle=[&](Point a,Point b,Point c){
            float dx=b.x-a.x,dy=b.y-a.y,ex=c.x-a.x,ey=c.y-a.y;
            float det=dx*ey-dy*ex;
            if(std::abs(det)<.0001f)return;
            int left=std::max(0,int(std::min({a.x,b.x,c.x})));
            int right=std::min(size-1,int(std::max({a.x,b.x,c.x})));
            int top=std::max(0,int(std::min({a.y,b.y,c.y})));
            int bottom=std::min(size-1,int(std::max({a.y,b.y,c.y})));
            float inv=1/det;
            for(int y=top;y<=bottom;y++)for(int x=left;x<=right;x++){
                float u=((x+.5f-a.x)*ey-(y+.5f-a.y)*ex)*inv;
                float v=((y+.5f-a.y)*dx-(x+.5f-a.x)*dy)*inv,w=1-u-v;
                if(std::min({u,v,w})<-.00001f)continue;
                float z=a.z*w+b.z*u+c.z*v;
                int idx=y*size+x;
                if(z<=depth[idx])continue;
                depth[idx]=z;
                V col=a.rgb*w+b.rgb*u+c.rgb*v;
                if(part.kind==1)col=face(col,a.local*w+b.local*u+c.local*v,active);
                pixels[idx]=0xff000000u|(byte(col.x)<<16)|(byte(col.y)<<8)|byte(col.z);
            }
        };
        int n=part.cols;
        for(int j=n;j<int(points.size());j++)if(j%n){
            triangle(points[j-n-1],points[j-n],points[j]);
            triangle(points[j-n-1],points[j-1],points[j]);
        }
    }
}
