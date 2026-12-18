// P113/1. Compile into private ABI DSO AND into the new plugin; no path lookup,
// creator, supervisor, credential writer, process launch or fallback here.
#include "lane113.hpp"
#include <time.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

namespace lane113 {
namespace {
const Authority* a=nullptr;
Ledger* l=nullptr;
bool attached=false, tried=false; // initialise once before any executor thread
N read(const N& p){return __atomic_load_n(&p,__ATOMIC_ACQUIRE);}
void put(N& p,N v){__atomic_store_n(&p,v,__ATOMIC_RELEASE);}
void once(N& p,N from,N to){
    require(__atomic_compare_exchange_n(&p,&from,to,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE));
}
bool any(const B* s,unsigned n){for(unsigned k=0;k<n;k++)if(s[k])return true;return false;}
void* region(int fd,std::size_t length,bool write){
    struct stat st{};
    const int flags=::fcntl(fd,F_GETFL), seals=::fcntl(fd,F_GET_SEALS);
    require(flags>=0 && (flags&O_ACCMODE)==(write?O_RDWR:O_RDONLY) &&
            seals>=0 && (seals&(F_SEAL_SHRINK|F_SEAL_GROW))==(F_SEAL_SHRINK|F_SEAL_GROW) &&
            ::fstat(fd,&st)==0 && S_ISREG(st.st_mode) && st.st_size==off_t(length));
    auto p=::mmap(nullptr,length,PROT_READ|(write?PROT_WRITE:0),MAP_SHARED,fd,0);
    require(p!=MAP_FAILED);
    return p;
}
void attach(bool plugin,const B* epoch){
    require(!tried); tried=true;
    a=static_cast<const Authority*>(region(authority_fd,sizeof(Authority),false));
    auto* out=static_cast<Ledger*>(region(evidence_fd,sizeof(Ledger),true));
    require(a->id.version==magic && out->id.version==magic && any(a->id.epoch,32) &&
            !std::memcmp(&a->id,&out->id,sizeof(Header)) &&
            (plugin || (epoch && !std::memcmp(epoch,a->id.epoch,32))));
    l=out;
    require(!read(l->halted) && !read(a->stopped));
    once(plugin?l->consumer:l->producer,0,1);
    if(plugin)require(read(l->producer)==1);
    attached=true;
}
void live(){
    require(attached && !read(l->halted) && !read(a->stopped) &&
            read(l->producer)==1 && read(l->consumer)==1);
}
const Key& key(unsigned i){
    live();
    require(i<3 && read(a->g[i].ready)==1);
    return a->g[i].key;
}
void sane(const Key& k,unsigned i){
    require(k.slot==i && !std::memcmp(k.epoch,a->id.epoch,32) &&
            any(k.ticket,32) && any(k.binding,32) && any(k.gid,24) &&
            k.n && k.n<=256 && k.start && k.wall>k.start &&
            k.wall-k.start==240*sec && k.wall<=0x7fffffffffffffffULL &&
            k.start<k.checked && k.checked<k.expires && k.expires<=k.ceiling &&
            k.ceiling<=k.wall && k.expires<=k.physical && k.physical<=k.wall &&
            k.tx_bound && k.tx_bound<k.expires && k.step_bound && k.step_bound<k.physical &&
            ((k.domain==1 && k.physical==k.expires) || k.domain==2));
    for(unsigned j=0;j<i;j++){
        const auto& old=key(j);
        const auto& r=l->slots[j];
        require(read(r.tx)==4 && read(r.rx)==3 && old.slot==j &&
                std::memcmp(old.ticket,k.ticket,32) && !std::memcmp(old.gid,k.gid,24));
        if(j+1==i)require(r.v<=k.checked && k.ceiling<=r.u+30*sec);
    }
}
void stage(unsigned i,const B* bytes,N n){
    const auto& k=key(i);
    require(bytes && n==sizeof(Key) && !std::memcmp(&k,bytes,n));
    sane(k,i);
    auto& s=l->slots[i]; once(s.tx,0,1);
    require(!read(s.rx));
    std::memcpy(&s.submitted,bytes,n);
    live(); put(s.tx,2);
}
void begin(unsigned i,N u){
    const auto& k=key(i); auto& s=l->slots[i];
    require(read(s.tx)==2 && k.checked<=u && u<k.expires-k.tx_bound &&
            u<k.physical && !read(s.rx));
    s.u=u;
    live(); const auto t=now();
    require(u<=t && t<k.expires && t<k.physical);
    once(s.tx,2,3); // publish intent is irrevocably spent even on Python exception
}
void returned(unsigned i,N v,N ok){
    require(l && i<3);
    auto& s=l->slots[i];
    require(read(s.tx)==3);
    s.v=v;
    const bool in=ok==1 && s.u<=v && v<a->g[i].key.expires &&
                  v-s.u<=a->g[i].key.tx_bound;
    once(s.tx,3,in?4:5); // retain observed edge before testing shared failure
    require(in); live();
}
void close_slot(unsigned i,B* dest,N n){
    const auto& k=key(i); const auto& s=l->slots[i];
    require(dest && n==sizeof(Slot) && read(s.tx)==4 && read(s.rx)==3 &&
            !std::memcmp(&s.submitted,&k,sizeof(k)));
    std::memcpy(dest,&s,n);
    live();
}
}
N now() noexcept {
    timespec t{};
    if(::clock_gettime(CLOCK_MONOTONIC,&t) || t.tv_sec<0 ||
       t.tv_sec>9223372035LL || t.tv_nsec<0 || t.tv_nsec>=1000000000)return 0;
    return N(t.tv_sec)*sec+N(t.tv_nsec);
}
void halt() noexcept { if(l)put(l->halted,1); }
void end_plugin() noexcept { if(l)put(l->consumer,2); }
void require(bool ok){if(!ok){halt();throw std::runtime_error("P113: rejected or uncertain");}}
void attach_plugin(){
    attach(true,nullptr);
    // Child only: these must not be inherited by any later exec.
    require(!::fcntl(authority_fd,F_SETFD,FD_CLOEXEC) && !::fcntl(evidence_fd,F_SETFD,FD_CLOEXEC));
}
N bits(double x){N n;std::memcpy(&n,&x,sizeof(n));return n;}
void take(unsigned i,N arrival,const B* gid,std::size_t width,N sim,
          const Point* path,std::size_t count){
    const auto& k=key(i); auto& s=l->slots[i];
    const auto tx=read(s.tx);
    require((tx==3 || tx==4) && width==24 && count && count<=256);
    once(s.rx,0,1);
    s.arrival=arrival; s.sim=sim; s.n=count;
    std::memcpy(s.actual_gid,gid,24); std::memcpy(s.observed,path,count*sizeof(Point));
    sane(k,i);
    require(!std::memcmp(&s.submitted,&k,sizeof(k)) && !std::memcmp(gid,k.gid,24) &&
            k.n==count && sim==i*turn && !std::memcmp(path,k.path,count*sizeof(Point)) &&
            s.u<=arrival && s.u>=k.checked);
    live(); const auto t=now();
    require(arrival<=t && t<k.expires && t<k.physical);
    once(s.rx,1,2);
}
void Flight::enter(unsigned j){
    const auto& k=key(i); auto& s=l->slots[i];
    require(j<=100 && read(s.rx)==2);
    const auto& step=s.execution[0];
    if(j)require(read(step.state)==1);
    if(j>1)require(read(s.execution[j-1].state)==2);
    auto& e=s.execution[j]; require(!read(e.state));
    const auto prev=!j?s.arrival:(j==1?step.lo:s.execution[j-1].hi);
    live(); const auto t=e.lo=now();
    if(!t || t<prev || t>=k.physical ||
       (!j && (t>=k.expires || t>=k.physical-k.step_bound))){
        put(e.state,4); require(false);
    }
    once(e.state,0,1);
}
void Flight::leave(unsigned j,bool ok){
    const auto t=now();
    auto& s=l->slots[i]; auto& e=s.execution[j];
    e.hi=t;
    const auto& k=a->g[i].key;
    const bool complete=ok && t>=e.lo && t<k.physical &&
        (j || (t-e.lo<=k.step_bound && read(s.execution[100].state)==2 &&
               s.execution[100].hi<=t));
    once(e.state,1,complete?2:3);
    require(complete); live();
}
void Flight::finish(){
    key(i);
    auto& s=l->slots[i];
    require(read(s.execution[0].state)==2);
    once(s.rx,2,3);
}
static_assert(sizeof(Slot)==15000 && sizeof(Authority)==19128 && sizeof(Ledger)==45064 &&
              offsetof(Slot,execution)==12576,"P113/1 receipt ABI");
} // namespace lane113

// Python ABI is linked only into the private DSO.
#ifdef P113_PRIVATE
#define ABI(name,signature,body) extern "C" __attribute__((visibility("default"))) \
int name signature noexcept {try{lane113::body;return 1;}catch(...){lane113::halt();return 0;}}
using U=lane113::N; using Byte=lane113::B;
ABI(p113_attach,(const Byte* e),attach(false,e))
ABI(p113_stage,(unsigned i,const Byte* p,U n),stage(i,p,n))
ABI(p113_begin,(unsigned i,U t),begin(i,t))
ABI(p113_return,(unsigned i,U t,U ok),returned(i,t,ok))
ABI(p113_close,(unsigned i,Byte* p,U n),close_slot(i,p,n))
ABI(p113_halt,(),halt())
#endif
