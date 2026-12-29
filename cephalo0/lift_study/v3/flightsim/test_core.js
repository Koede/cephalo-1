const S=require('./sim_core.js');
function run(opts,script,T,env,verbose){
  const c=S.makeConfig(opts), st=S.newState(c); const dt=1/480; const log=[]; st.armed=true; env=env||{};
  const n=Math.round(T/dt); let maxtilt=0, maxz=0, minz=9, maxr=0;
  for(let i=0;i<n;i++){
    const inp=Object.assign({climb:0,yaw:0,fwd:0,right:0},script(st.t,st));
    S.step(c,st,inp,env,dt);
    if(st.ctl.tilt>maxtilt) maxtilt=st.ctl.tilt; maxr=Math.max(maxr,Math.abs(st.w[2]));
    if(verbose&&i%(480*2)===0){const L=st.ctl; log.push([st.t.toFixed(0),'p',st.p.map(x=>x.toFixed(1)).join(','),'v',st.v.map(x=>x.toFixed(2)).join(','),'tilt',(L.tilt*57.3).toFixed(1),'psi',(L.psi*57.3).toFixed(0),'r',st.w[2].toFixed(2),'u',(L.u||[]).map(x=>x.toFixed(2)).join('/'),'d',st.d.map(x=>(x*1000).toFixed(0)).join(','),'fl',Object.entries(L.flags||{}).filter(e=>e[1]).map(e=>e[0]).join('+')].join(' '));}
    if(st.crashed){log.push('CRASH '+st.msg+' t='+st.t.toFixed(1));break;}
  }
  return {st,log,c,maxtilt,maxr};
}
module.exports={run};
if(require.main===module){
  const hc=S.hoverCheck({});
  console.log('hover',JSON.stringify({T:hc.T.map(x=>+x.toFixed(1)),u:hc.u.map(x=>+x.toFixed(2)),rpm:hc.rpm.map(Math.round),Pel:Math.round(hc.Pel),margin:+hc.margin.toFixed(2),t:+hc.tHover.toFixed(2),Hz:+hc.Hz.toFixed(2),tau:+hc.tauMax.toFixed(3)}));
  const sc=t=> t<2?{}: t<8?{climb:0.5}: t<14?{}: t<26?{fwd:0.8}: t<34?{}: t<40?{yaw:0.5}: {};
  let r=run({},sc,50,{},true); console.log(r.log.join('\n')); console.log('maxtilt',(r.maxtilt*57.3).toFixed(1),'max yaw rate',r.maxr.toFixed(2));
}
