// Deterministic offline ray/triangle first-hit test. Geometry is never sent to the planner.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numeric>
#include <vector>
namespace {
using Vec = std::array<double,3>;
Vec minus_(Vec a,const Vec& b) { for(int k=0;k<3;++k)a[k]-=b[k]; return a; }
Vec get(const double* x) {return {x[0],x[1],x[2]};}
double dot(const Vec& a,const Vec& b) {return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
Vec cross(const Vec& a,const Vec& b) {
  return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};
}
struct Triangle {Vec v,e1,e2,c; int id;};
struct Box {
  Vec lo{1e99,1e99,1e99}, hi{-1e99,-1e99,-1e99};
  void add(const Vec& p) {
    for(int i=0;i<3;++i) {lo[i]=std::min(lo[i],p[i]-1e-9);hi[i]=std::max(hi[i],p[i]+1e-9);}
  }
  double entry(const Vec& o, const Vec& inv, double a, double b) const {
    for(int k=0;k<3;++k) {
      if(!std::isfinite(inv[k])) { if(o[k]<lo[k]||o[k]>hi[k])return 1e100; continue; }
      double x=(lo[k]-o[k])*inv[k],y=(hi[k]-o[k])*inv[k];
      a=std::max(a,std::min(x,y)); b=std::min(b,std::max(x,y));
    }
    return a<=b?a:1e100;
  }
};
struct Node { Box box; int start=0,stop=0,left=-1,right=-1; };
struct Mesh {
  std::vector<Triangle> tris;
  std::vector<Node> nodes;
  explicit Mesh(const double* xyz, int count) {
    tris.reserve(count);
    for(int j=0;j<count;++j,xyz+=9) {
      Vec a=get(xyz),b=get(xyz+3),c=get(xyz+6),mid;
      for(int k=0;k<3;++k)mid[k]=(a[k]+b[k]+c[k])/3;
      tris.push_back({a,minus_(b,a),minus_(c,a),mid,j});
    }
    build(0,count);
  }
  int build(int start,int stop) {
    Node n; Box centers;
    for(int j=start;j<stop;++j) {
      const auto& t=tris[j]; Vec b=t.v,c=t.v;
      for(int k=0;k<3;++k) {b[k]+=t.e1[k];c[k]+=t.e2[k];}
      n.box.add(t.v);n.box.add(b);n.box.add(c);centers.add(t.c);
    }
    const int id=static_cast<int>(nodes.size());nodes.emplace_back();
    if(stop-start<=6) {n.start=start;n.stop=stop;}
    else {
      Vec delta=minus_(centers.hi,centers.lo);
      const int d=static_cast<int>(std::max_element(delta.begin(),delta.end())-delta.begin());
      int m=(start+stop)/2;
      std::nth_element(tris.begin()+start,tris.begin()+m,tris.begin()+stop,
        [d](const Triangle& a,const Triangle& b){return a.c[d]<b.c[d]||(a.c[d]==b.c[d]&&a.id<b.id);});
      n.left=build(start,m);n.right=build(m,stop);
    }
    nodes[id]=n;return id;
  }
  void visit(int id,const Vec& o,const Vec& dir,const Vec& inv,double near,double& best,int& hit) const {
    const auto& n=nodes[id];
    if(n.left!=-1) {
      const double a=nodes[n.left].box.entry(o,inv,near,best),b=nodes[n.right].box.entry(o,inv,near,best);
      if(a<b) {
        if(a<=best)visit(n.left,o,dir,inv,near,best,hit);
        if(b<=best)visit(n.right,o,dir,inv,near,best,hit);
      } else {
        if(b<=best)visit(n.right,o,dir,inv,near,best,hit);
        if(a<=best)visit(n.left,o,dir,inv,near,best,hit);
      }
      return;
    }
    for(int j=n.start;j<n.stop;++j) {
      const auto& t=tris[j]; const Vec p=cross(dir,t.e2);
      const double det=dot(t.e1,p); if(std::abs(det)<1e-13)continue;
      const Vec a=minus_(o,t.v); double u=dot(a,p)/det;
      if(u< -1e-9||u>1+1e-9)continue;
      const Vec q=cross(a,t.e1); const double v=dot(dir,q)/det;
      if(v< -1e-9||u+v>1+1e-9)continue;
      double r=dot(t.e2,q)/det;
      if(r>=near&&(r<best||(r==best&&(hit<0||t.id<hit)))) {best=r;hit=t.id;}
    }
  }
};
}
extern "C" {
void* surface_build(const double* xyz,int n) {
  if(!xyz||n<=0)return nullptr;
  try{return new Mesh(xyz,n);}catch(...){return nullptr;}
}
void surface_free(void* mesh) {delete static_cast<Mesh*>(mesh);}
void surface_cast(void* mesh, const double* origin, int stride, const double* directions, int n,
                  double near, double far, double* distance, int* index) {
  const Mesh& m=*static_cast<Mesh*>(mesh);
  for(int i=0;i<n;++i) {
    const Vec d=get(directions+i*3),o=get(origin+i*stride); Vec inv;
    for(int k=0;k<3;++k)inv[k]=d[k]==0?std::numeric_limits<double>::infinity():1./d[k];
    double best=far;int hit=-1;
    m.visit(0,o,d,inv,near,best,hit);
    distance[i]=hit==-1?std::numeric_limits<double>::infinity():best;index[i]=hit;
  }
}
}
