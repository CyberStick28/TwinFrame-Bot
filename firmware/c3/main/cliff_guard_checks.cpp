#include "cliff_guard.hpp"
using namespace cliff;
// Synthetic numbers test boundary behaviour; they are NOT vehicle defaults.
constexpr Config cfg{true,{true,100,20,50,5},{true,80,20,50,5},200,400,200};
constexpr Sample front{true,100,1000}, rear{true,80,1000};
constexpr bool checks() {
    State st{};
    if (!valid_config(cfg)) return false;
    auto x=apply(st,cfg,front,rear,1000,500,500);
    if(x.left!=500 || x.pwm_cap!=400) return false;
    x=apply(st,cfg,{true,120,1000},rear,1000,500,500);
    if(x.pwm_cap!=200 || x.reason!=Reason::Slow) return false;
    x=apply(st,cfg,{true,150,1000},rear,1000,500,500);
    if(x.left || x.right || !st.front_latched) return false;
    x=apply(st,cfg,front,rear,1000,500,500);
    if(x.left || x.reason!=Reason::Latched) return false;
    x=apply(st,cfg,front,rear,1000,-500,-500);
    if(x.left!=-500) return false; // retreat only toward measured safe side
    if(acknowledge(st,cfg,front,rear,1000,false)) return false;
    if(acknowledge(st,cfg,{true,118,1000},rear,1000,true)) return false;
    if(!acknowledge(st,cfg,front,rear,1000,true)) return false;
    x=apply(st,cfg,front,{false,8190,1000},1000,-500,-500);
    if(x.left || x.reason!=Reason::Invalid) return false;
    st={};x=apply(st,cfg,{true,100,799},rear,1000,500,500);
    if(x.left || x.reason!=Reason::Stale) return false;
    st={};x=apply(st,cfg,{true,100,1001},rear,1000,500,500);
    if(x.left || x.reason!=Reason::Stale) return false;
    st={};x=apply(st,cfg,{true,100,800},rear,1000,500,500);
    if(x.left!=500) return false; // exact expiry boundary
    x=apply(st,cfg,front,rear,1000,500,-500);
    if(x.left || x.right || x.reason!=Reason::TurnBlocked) return false;
    Config missing=cfg;missing.rear.calibrated=false;
    x=apply(st,missing,front,rear,1000,500,500);
    if(x.left || x.reason!=Reason::Uncalibrated) return false;
    Config disabled{};x=apply(st,disabled,front,rear,1000,500,500);
    if(x.left!=500 || x.protected_mode || x.reason!=Reason::Disabled) return false;
    Config bad=cfg;bad.front.stop_delta_mm=bad.front.slow_delta_mm;
    if(valid_config(bad)) return false;
    bad=cfg;bad.speed_limit=1001;if(valid_config(bad))return false;
    return true;
}
static_assert(checks(), "Cliff guard boundary/invalid/stale/latch/retreat checks failed");
