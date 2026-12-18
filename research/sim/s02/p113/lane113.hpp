#pragma once
// P113/1. Linux aarch64 LE, pinned C++17 ABI. Private timelane, never a grant.
// Authority and ledger are distinct, supervisor-owned, one launch, no recycling.
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <stdexcept>
#include <memory>

namespace lane113 {
using N=std::uint64_t;
using B=unsigned char;
static_assert(__atomic_always_lock_free(8,nullptr),"shared atomic ABI");
static_assert(sizeof(double)==8 && __BYTE_ORDER__==__ORDER_LITTLE_ENDIAN__,"wire ABI");
constexpr int authority_fd=113, evidence_fd=114;
constexpr N magic=0x3131334256440001ULL, turn=100000000, sec=1000000000;
struct Point { N until,d,yaw; };
struct Key {
    B epoch[32],ticket[32],binding[32],gid[24];
    N slot,start,wall,checked,expires,ceiling,physical,tx_bound,step_bound,domain,n;
    Point path[256];
};
static_assert(offsetof(Key,path)==208 && sizeof(Key)==6352,"P113/1 key ABI");
struct Header { N version; B epoch[32]; };
struct Grant { N ready; Key key; };
struct Authority { Header id; N stopped; Grant g[3]; };
struct Span { N state,lo,hi; }; // 0 absent, 1 started, 2 returned, 3 failed, 4 denied
struct Slot {
    N tx,rx,u,v,arrival; // independent publish/claim states
    Key submitted;
    B actual_gid[24];
    N sim,n;
    Point observed[256];
    Span execution[101]; // index 0 encloses ticks 1..100
};
struct Ledger { Header id; N halted,producer,consumer; Slot slots[3]; };
// No copying a live Ledger. Read each single-writer payload only after acquire
// of the corresponding release flag, or after external proof of quiescence.
N now() noexcept;
void attach_plugin();
void end_plugin() noexcept;
void halt() noexcept;
void require(bool ok);
N bits(double);
struct Flight {
    const unsigned i;
    explicit Flight(unsigned slot):i(slot){}
    void enter(unsigned j);
    void leave(unsigned j,bool ok);
    template<class F> void invoke(unsigned j,F&& call) {
        enter(j);
        try { call(); }
        catch (...) {
            try { leave(j,false); } catch (...) { halt(); }
            throw;
        }
        leave(j,true);
    }
    void finish();
};
void take(unsigned i,N arrival,const B* gid,std::size_t width,N sim,
          const Point* path,std::size_t count);
struct Sequence {
    unsigned next=0;
    template<class Packet,class Info>
    std::shared_ptr<Flight> accept(const Packet& p,N arrival,const Info& info) {
        require(next<3 && p.header.stamp.sec==0 && p.header.stamp.nanosec==turn*next);
        require(!p.points.empty() && p.points.size()<=256);
        Point path[256]; unsigned n=0;
        for (const auto& v:p.points) {
            require(v.time_from_start.sec==0 && v.time_from_start.nanosec<=turn &&
                    v.positions.size()==2);
            path[n++]={v.time_from_start.nanosec,bits(v.positions[0]),bits(v.positions[1])};
        }
        const auto& g=info.get_rmw_message_info().publisher_gid;
        require(g.implementation_identifier &&
                std::strcmp(g.implementation_identifier,"rmw_fastrtps_cpp")==0);
        auto f=std::make_shared<Flight>(next);
        take(next,arrival,g.data,sizeof(g.data),p.header.stamp.nanosec,path,n);
        ++next;
        return f;
    }
};
}
