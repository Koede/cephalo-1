const S=require('./sim_core.js');
function flight(opts,env,landAt){
  const c=S.makeConfig(opts), st=S.newState(c); const dt=1/480; st.armed=true; st.ctl.zHold=3; let landed=false, tl=null;
  for(let i=0;i<480*400;i++){
    const pct=(c.battWh*c.usable-st.Wh)/(c.battWh*c.usable)*100;
    if(!st.ctl.landing && (st.t>landAt || pct<8)){st.ctl.landing=true; tl=st.t;}
    S.step(c,st,{climb:0,yaw:0,fwd:0,right:0},env,dt);
    if(st.crashed||!st.armed&&st.t>5) break;
  }
  console.log(JSON.stringify(opts),JSON.stringify(env),'landing started',tl&&tl.toFixed(0),'end t',st.t.toFixed(0),'crashed',st.crashed,st.msg,'armed',st.armed,'z',st.p[2].toFixed(2),'drift',Math.hypot(st.p[0],st.p[1]).toFixed(1),'Wh',st.Wh.toFixed(1));
}
flight({},{},30);
flight({},{wind:5},30);
flight({},{},9999);
flight({batt80:1},{},9999);
flight({massScale:1.15},{},30);
