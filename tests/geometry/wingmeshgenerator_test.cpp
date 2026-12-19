///
/// Created by Harel on 19/12/2026.
///

#include <gtest/gtest.h>
#include "core/geometry/wingmeshgenerator.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <set>
#include <type_traits>
#include <utility>
#include <vector>

namespace {
using namespace airfoil::geometry;
using airfoil::math::Vector2;
using airfoil::math::Vector3;
using Points = std::vector<Vector2>;

struct Profile {
    Points upper, lower;
    double chord = 0.2, span = 0.5;
    Wing wing() const { return Wing(Airfoil("Test", chord, upper, lower), span); }
    Points polygon() const {
        Points p = upper;
        for (std::size_t k = lower.size(); k > 1; --k) {
            const auto &v = lower[k-1];
            if (k == lower.size() && v.x == upper.back().x && v.y == upper.back().y) continue;
            p.push_back(v);
        }
        return p;
    }
};
Profile diamond() { return {{{0,0},{.5,.1},{1,0}}, {{0,0},{.5,-.1},{1,0}}}; }
Profile blunt() { return {{{0,0},{.25,.12},{.75,.08},{1,.02}}, {{0,0},{.5,-.04},{1,-.02}}}; }
Profile concave() { return {{{0,0},{.125,.125},{.375,.03125},{.625,.125},{1,0}}, {{0,0},{.25,-.125},{.5,-.03125},{.75,-.125},{1,0}}}; }
Profile collinear() { return {{{0,0},{.25,.0625},{.5,.125},{.75,.0625},{1,0}}, {{0,0},{.25,-.0625},{.5,-.125},{.75,-.0625},{1,0}}}; }
Profile triangle() { return {{{0,0},{.5,.125},{1,0}}, {{0,0},{1,0}}}; }
Profile flatBlunt() { return {{{0,0},{.25,.125},{.5,.125},{.75,.125},{1,.125}}, {{0,0},{.25,-.125},{.5,-.125},{.75,-.125},{1,-.125}}}; }
long double cross(const Vector2 &a, const Vector2 &b, const Vector2 &c) {
    return (static_cast<long double>(b.x)-a.x)*(static_cast<long double>(c.y)-a.y)
         - (static_cast<long double>(b.y)-a.y)*(static_cast<long double>(c.x)-a.x);
}
long double area(const Points &p) {
    long double sum=0;
    for(std::size_t i=0;i<p.size();++i) {
        const auto &a=p[i], &b=p[(i+1)%p.size()];
        sum+=static_cast<long double>(a.x)*b.y-static_cast<long double>(a.y)*b.x;
    }
    return std::abs(sum)/2;
}
long double perimeter(const Points &p) {
    long double sum=0;
    for(std::size_t i=0;i<p.size();++i) {
        const auto &a=p[i], &b=p[(i+1)%p.size()];
        sum+=std::hypot(static_cast<long double>(b.x)-a.x,static_cast<long double>(b.y)-a.y);
    }
    return sum;
}
void relative(double actual, long double expected, double tolerance=1e-10) {
    ASSERT_TRUE(std::isfinite(actual));
    ASSERT_GT(expected,0);
    EXPECT_NEAR(static_cast<long double>(actual)/expected,1.0L,tolerance);
}
void verify(const Profile &profile) {
    const auto p=profile.polygon();
    const auto w=profile.wing();
    const auto m=WingMeshGenerator::generate(w);
    const auto &v=m.getVertices();
    const auto &t=m.getTriangles();
    const auto n=p.size();
    ASSERT_EQ(v.size(),2*n);
    ASSERT_EQ(t.size(),4*n-4);
    EXPECT_FALSE(m.isEmpty());
    EXPECT_TRUE(m.isWatertight());
    EXPECT_TRUE(m.hasConsistentWinding());
    const long double c=profile.chord,s=profile.span;
    relative(m.getSignedVolume(),area(p)*c*c*s);
    relative(m.getVolume(),area(p)*c*c*s);
    relative(m.getSurfaceArea(),2*area(p)*c*c+perimeter(p)*c*s);
    for(std::size_t i=0;i<n;++i) {
        for(std::size_t k=0;k<2;++k) {
            const auto &q=v[i+k*n];
            EXPECT_DOUBLE_EQ(q.x,p[i].x*profile.chord);
            EXPECT_DOUBLE_EQ(q.y,p[i].y*profile.chord);
            EXPECT_DOUBLE_EQ(q.z,(k?1:-1)*profile.span/2);
        }
    }
    std::map<std::pair<std::size_t,std::size_t>,int> edges,directed;
    std::set<std::array<std::size_t,3>> faces;
    std::set<std::size_t> used;
    std::size_t bottom=0,top=0,sides=0;
    long double bottomArea=0,topArea=0;
    for(std::size_t i=0;i<t.size();++i) {
        SCOPED_TRACE(i);
        const auto [a,b,d]=t[i];
        ASSERT_LT(a,v.size()); ASSERT_LT(b,v.size()); ASSERT_LT(d,v.size());
        ASSERT_NE(a,b); ASSERT_NE(b,d); ASSERT_NE(d,a);
        std::array<std::size_t,3> face{a,b,d};
        std::ranges::sort(face);
        EXPECT_TRUE(faces.insert(face).second);
        used.insert(a); used.insert(b); used.insert(d);
        for(auto [u,z]: {std::pair{a,b},std::pair{b,d},std::pair{d,a}}) {
            ++edges[std::minmax(u,z)]; ++directed[{u,z}];
        }
        const auto normal=m.getTriangleNormal(i);
        EXPECT_NEAR(normal.magnitude(),1.0,1e-12);
        EXPECT_GT(m.getTriangleArea(i),0);
        if(a<n && b<n && d<n) {
            ++bottom; bottomArea+=m.getTriangleArea(i);
            EXPECT_NEAR(normal.z,-1,1e-12);
            EXPECT_LT(cross(p[a],p[b],p[d]),0);
        } else if(a>=n && b>=n && d>=n) {
            ++top; topArea+=m.getTriangleArea(i);
            EXPECT_NEAR(normal.z,1,1e-12);
            EXPECT_GT(cross(p[a-n],p[b-n],p[d-n]),0);
        } else {
            ++sides;
            std::set<std::size_t> local{a%n,b%n,d%n};
            ASSERT_EQ(local.size(),2u);
            auto u=*local.begin(),z=*local.rbegin();
            if((z+1)%n==u) std::swap(u,z);
            ASSERT_EQ((u+1)%n,z);
            const double dx=p[z].x-p[u].x,dy=p[z].y-p[u].y;
            const double length=std::hypot(dx,dy);
            EXPECT_NEAR(normal.x,-dy/length,1e-10);
            EXPECT_NEAR(normal.y,dx/length,1e-10);
            EXPECT_NEAR(normal.z,0,1e-12);
        }
    }
    EXPECT_EQ(bottom,n-2); EXPECT_EQ(top,n-2); EXPECT_EQ(sides,2*n);
    relative(static_cast<double>(bottomArea),area(p)*c*c);
    relative(static_cast<double>(topArea),area(p)*c*c);
    EXPECT_EQ(used.size(),v.size());
    for(const auto &[edge,count]:edges) {
        EXPECT_EQ(count,2);
        EXPECT_EQ(directed[edge],1);
        EXPECT_EQ((directed[{edge.second,edge.first}]),1);
    }
    EXPECT_EQ(static_cast<long long>(v.size())-static_cast<long long>(edges.size())+static_cast<long long>(t.size()),2);
    const auto bounds=m.getBounds();
    const auto [xmin,xmax]=std::ranges::minmax_element(p,{},&Vector2::x);
    const auto [ymin,ymax]=std::ranges::minmax_element(p,{},&Vector2::y);
    EXPECT_DOUBLE_EQ(bounds.min.x,xmin->x*profile.chord);
    EXPECT_DOUBLE_EQ(bounds.max.x,xmax->x*profile.chord);
    EXPECT_DOUBLE_EQ(bounds.min.y,ymin->y*profile.chord);
    EXPECT_DOUBLE_EQ(bounds.max.y,ymax->y*profile.chord);
    EXPECT_DOUBLE_EQ(bounds.min.z,-profile.span/2);
    EXPECT_DOUBLE_EQ(bounds.max.z,profile.span/2);
}
TEST(WingMeshGeneratorTest, Diamond) { verify(diamond()); }
TEST(WingMeshGeneratorTest, OpenTrailingEdgeUnequalCounts) { verify(blunt()); }
TEST(WingMeshGeneratorTest, MultipleConcavities) { verify(concave()); }
TEST(WingMeshGeneratorTest, CollinearBoundaryVertices) { verify(collinear()); }
TEST(WingMeshGeneratorTest, MinimumClosedBoundary) { verify(triangle()); }
TEST(WingMeshGeneratorTest, FlatSurfacesWithBluntEdge) { verify(flatBlunt()); }
TEST(WingMeshGeneratorTest, MinimumOpenBoundary) { verify({{{0,0},{1,.125}},{{0,0},{1,-.125}}}); }
TEST(WingMeshGeneratorTest, AsymmetricCamber) { verify({{{0,0},{.25,.2},{.5,.25},{1,0}},{{0,0},{.5,.05},{1,0}}}); }
TEST(WingMeshGeneratorTest, DiamondAnalyticValues) {
    const auto m=WingMeshGenerator::generate(diamond().wing());
    EXPECT_NEAR(m.getVolume(),.002,1e-14);
    EXPECT_NEAR(m.getSurfaceArea(),.008+.2*std::sqrt(1.04),1e-14);
}
TEST(WingMeshGeneratorTest, IndependentMeshes) {
    const auto w=diamond().wing();
    auto a=WingMeshGenerator::generate(w);
    const auto b=WingMeshGenerator::generate(w);
    a.clear();
    EXPECT_EQ(b.getVertexCount(),8u);
    EXPECT_EQ(b.getTriangleCount(),12u);
    EXPECT_DOUBLE_EQ(w.getSpan(),.5);
    EXPECT_DOUBLE_EQ(w.getChordLength(),.2);
}
TEST(WingMeshGeneratorTest, API) {
    EXPECT_FALSE(std::is_default_constructible_v<WingMeshGenerator>);
    EXPECT_TRUE((std::is_same_v<decltype(WingMeshGenerator::generate(std::declval<const Wing&>())),Mesh>));
}
TEST(WingMeshGeneratorTest, DiamondScale0) { auto p=diamond(); p.chord=1; p.span=1; verify(p); }
TEST(WingMeshGeneratorTest, DiamondScale1) { auto p=diamond(); p.chord=0.001; p.span=0.001; verify(p); }
TEST(WingMeshGeneratorTest, DiamondScale2) { auto p=diamond(); p.chord=1000; p.span=1000; verify(p); }
TEST(WingMeshGeneratorTest, DiamondScale3) { auto p=diamond(); p.chord=9.9999999999999995e-07; p.span=1000000; verify(p); }
TEST(WingMeshGeneratorTest, DiamondScale4) { auto p=diamond(); p.chord=1000000; p.span=9.9999999999999995e-07; verify(p); }
TEST(WingMeshGeneratorTest, DiamondScale5) { auto p=diamond(); p.chord=0.125; p.span=8; verify(p); }
TEST(WingMeshGeneratorTest, DiamondScale6) { auto p=diamond(); p.chord=8; p.span=0.125; verify(p); }
TEST(WingMeshGeneratorTest, DiamondScale7) { auto p=diamond(); p.chord=9.9999999999999995e-21; p.span=9.9999999999999995e-21; verify(p); }
TEST(WingMeshGeneratorTest, DiamondScale8) { auto p=diamond(); p.chord=1e+20; p.span=1e+20; verify(p); }
TEST(WingMeshGeneratorTest, ConcaveScale0) { auto p=concave(); p.chord=1; p.span=1; verify(p); }
TEST(WingMeshGeneratorTest, ConcaveScale1) { auto p=concave(); p.chord=0.001; p.span=0.001; verify(p); }
TEST(WingMeshGeneratorTest, ConcaveScale2) { auto p=concave(); p.chord=1000; p.span=1000; verify(p); }
TEST(WingMeshGeneratorTest, ConcaveScale3) { auto p=concave(); p.chord=9.9999999999999995e-07; p.span=1000000; verify(p); }
TEST(WingMeshGeneratorTest, ConcaveScale4) { auto p=concave(); p.chord=1000000; p.span=9.9999999999999995e-07; verify(p); }
TEST(WingMeshGeneratorTest, ConcaveScale5) { auto p=concave(); p.chord=0.125; p.span=8; verify(p); }
TEST(WingMeshGeneratorTest, ConcaveScale6) { auto p=concave(); p.chord=8; p.span=0.125; verify(p); }
TEST(WingMeshGeneratorTest, ConcaveScale7) { auto p=concave(); p.chord=9.9999999999999995e-21; p.span=9.9999999999999995e-21; verify(p); }
TEST(WingMeshGeneratorTest, ConcaveScale8) { auto p=concave(); p.chord=1e+20; p.span=1e+20; verify(p); }
TEST(WingMeshGeneratorTest, BluntScale0) { auto p=blunt(); p.chord=1; p.span=1; verify(p); }
TEST(WingMeshGeneratorTest, BluntScale1) { auto p=blunt(); p.chord=0.001; p.span=0.001; verify(p); }
TEST(WingMeshGeneratorTest, BluntScale2) { auto p=blunt(); p.chord=1000; p.span=1000; verify(p); }
TEST(WingMeshGeneratorTest, BluntScale3) { auto p=blunt(); p.chord=9.9999999999999995e-07; p.span=1000000; verify(p); }
TEST(WingMeshGeneratorTest, BluntScale4) { auto p=blunt(); p.chord=1000000; p.span=9.9999999999999995e-07; verify(p); }
TEST(WingMeshGeneratorTest, BluntScale5) { auto p=blunt(); p.chord=0.125; p.span=8; verify(p); }
TEST(WingMeshGeneratorTest, BluntScale6) { auto p=blunt(); p.chord=8; p.span=0.125; verify(p); }
TEST(WingMeshGeneratorTest, BluntScale7) { auto p=blunt(); p.chord=9.9999999999999995e-21; p.span=9.9999999999999995e-21; verify(p); }
TEST(WingMeshGeneratorTest, BluntScale8) { auto p=blunt(); p.chord=1e+20; p.span=1e+20; verify(p); }
TEST(WingMeshGeneratorTest, CollinearScale0) { auto p=collinear(); p.chord=1; p.span=1; verify(p); }
TEST(WingMeshGeneratorTest, CollinearScale1) { auto p=collinear(); p.chord=0.001; p.span=0.001; verify(p); }
TEST(WingMeshGeneratorTest, CollinearScale2) { auto p=collinear(); p.chord=1000; p.span=1000; verify(p); }
TEST(WingMeshGeneratorTest, CollinearScale3) { auto p=collinear(); p.chord=9.9999999999999995e-07; p.span=1000000; verify(p); }
TEST(WingMeshGeneratorTest, CollinearScale4) { auto p=collinear(); p.chord=1000000; p.span=9.9999999999999995e-07; verify(p); }
TEST(WingMeshGeneratorTest, CollinearScale5) { auto p=collinear(); p.chord=0.125; p.span=8; verify(p); }
TEST(WingMeshGeneratorTest, CollinearScale6) { auto p=collinear(); p.chord=8; p.span=0.125; verify(p); }
TEST(WingMeshGeneratorTest, CollinearScale7) { auto p=collinear(); p.chord=9.9999999999999995e-21; p.span=9.9999999999999995e-21; verify(p); }
TEST(WingMeshGeneratorTest, CollinearScale8) { auto p=collinear(); p.chord=1e+20; p.span=1e+20; verify(p); }
TEST(WingMeshGeneratorTest, DenseZigzag4) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<4;++i) {
        const double x=static_cast<double>(i)/4;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag5) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<5;++i) {
        const double x=static_cast<double>(i)/5;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag6) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<6;++i) {
        const double x=static_cast<double>(i)/6;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag7) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<7;++i) {
        const double x=static_cast<double>(i)/7;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag8) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<8;++i) {
        const double x=static_cast<double>(i)/8;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag9) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<9;++i) {
        const double x=static_cast<double>(i)/9;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag10) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<10;++i) {
        const double x=static_cast<double>(i)/10;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag11) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<11;++i) {
        const double x=static_cast<double>(i)/11;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag12) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<12;++i) {
        const double x=static_cast<double>(i)/12;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag13) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<13;++i) {
        const double x=static_cast<double>(i)/13;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag14) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<14;++i) {
        const double x=static_cast<double>(i)/14;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag15) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<15;++i) {
        const double x=static_cast<double>(i)/15;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag16) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<16;++i) {
        const double x=static_cast<double>(i)/16;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag17) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<17;++i) {
        const double x=static_cast<double>(i)/17;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag18) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<18;++i) {
        const double x=static_cast<double>(i)/18;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag19) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<19;++i) {
        const double x=static_cast<double>(i)/19;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag20) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<20;++i) {
        const double x=static_cast<double>(i)/20;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag21) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<21;++i) {
        const double x=static_cast<double>(i)/21;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag22) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<22;++i) {
        const double x=static_cast<double>(i)/22;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag23) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<23;++i) {
        const double x=static_cast<double>(i)/23;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, DenseZigzag24) {
    Profile p; p.chord=1; p.span=1;
    p.upper.push_back({0,0}); p.lower.push_back({0,0});
    for(int i=1;i<24;++i) {
        const double x=static_cast<double>(i)/24;
        p.upper.push_back({x,i%2?.125:.03125});
        p.lower.push_back({x,i%2?-.03125:-.125});
    }
    p.upper.push_back({1,0}); p.lower.push_back({1,0}); verify(p);
}
TEST(WingMeshGeneratorTest, SmallTrailingGap3) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-9); p.lower.back().y=-p.upper.back().y; verify(p); }
TEST(WingMeshGeneratorTest, SmallTrailingGap4) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-12); p.lower.back().y=-p.upper.back().y; verify(p); }
TEST(WingMeshGeneratorTest, SmallTrailingGap5) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-15); p.lower.back().y=-p.upper.back().y; verify(p); }
TEST(WingMeshGeneratorTest, SmallTrailingGap6) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-18); p.lower.back().y=-p.upper.back().y; verify(p); }
TEST(WingMeshGeneratorTest, SmallTrailingGap7) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-21); p.lower.back().y=-p.upper.back().y; verify(p); }
TEST(WingMeshGeneratorTest, SmallTrailingGap8) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-24); p.lower.back().y=-p.upper.back().y; verify(p); }
TEST(WingMeshGeneratorTest, SmallTrailingGap9) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-27); p.lower.back().y=-p.upper.back().y; verify(p); }
TEST(WingMeshGeneratorTest, SmallTrailingGap10) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-30); p.lower.back().y=-p.upper.back().y; verify(p); }
TEST(WingMeshGeneratorTest, SmallTrailingGap11) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-33); p.lower.back().y=-p.upper.back().y; verify(p); }
TEST(WingMeshGeneratorTest, SmallTrailingGap12) { auto p=blunt(); p.upper.back().y=std::ldexp(1.0,-36); p.lower.back().y=-p.upper.back().y; verify(p); }
} // namespace
