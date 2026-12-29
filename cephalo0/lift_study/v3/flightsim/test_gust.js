const {run}=require('./test_core.js');
const sc=t=> t<1?{}:{climb: t<9?0.5:0};
for(const trav of [0.03,0.06,0.10]) for(const g of [2,3,4,5]){
  const r=run({travel:trav},sc,90,{gust:g},false);
  console.log('travel',trav*1000,'mm gust',g,'drift',Math.hypot(r.st.p[0],r.st.p[1]).toFixed(1),'m maxtilt',(r.maxtilt*57.3).toFixed(1),'crashed',r.st.crashed,'alt',r.st.p[2].toFixed(1));
}
// gyro off comparison
for(const gy of [true,false]){ const r=run({gyro:gy},sc,90,{gust:3},false); console.log('gyro',gy,'gust3 drift',Math.hypot(r.st.p[0],r.st.p[1]).toFixed(1),'maxtilt',(r.maxtilt*57.3).toFixed(1)); }
