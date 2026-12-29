const {run}=require('./test_core.js'); const S=require('./sim_core.js');
function hoverHold(opts,env,T,label){
  const sc=t=> t<1?{}: {climb: t<9?0.5:0};
  const r=run(opts,sc,T,env,false);
  const st=r.st; const L=st.ctl;
  console.log(label.padEnd(34),'t',st.t.toFixed(0)+'s','pos',st.p.map(x=>x.toFixed(1)).join(','),'maxtilt',(r.maxtilt*57.3).toFixed(1),'Wh',st.Wh.toFixed(1),st.crashed?('CRASH '+st.msg):'', 'flags',JSON.stringify(Object.entries(L.flags||{}).filter(e=>e[1]).map(e=>e[0])));
  return r;
}
hoverHold({},{},60,'baseline hover 60 s');
hoverHold({},{wind:4},60,'wind 4 m/s');
hoverHold({},{wind:6},60,'wind 6 m/s');
hoverHold({},{gust:2},60,'gust 2');
hoverHold({},{gust:4},60,'gust 4');
hoverHold({massScale:1.15},{},60,'mass +15%');
hoverHold({dragCase:1},{},60,'drag +30%');
hoverHold({mass:8.19},{},60,'old legs 8.19 kg');
hoverHold({},{wind:3,gust:2},60,'wind 3 + gust 2');
// endurance
{
  const sc=t=> t<1?{}:{climb: t<9?0.5:0};
  for(const [o,l] of [[{}, 'endurance base'],[{massScale:1.15},'endurance mass+15'],[{batt80:1},'endurance batt-20'],[{dragCase:1},'endurance drag+30']]){
    const r=run(o,sc,900,{},false); console.log(l.padEnd(24),'end t',r.st.t.toFixed(0),'s crashed',r.st.crashed,r.st.msg, 'alt',r.st.p[2].toFixed(1));
  }
}
