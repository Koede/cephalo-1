import sys
here='/mnt/project-files/cephalo0/lift_study/v3/flightsim/'
t=open(here+'template.html').read()
t=t.replace('<script>/*SIMCORE*/</script>','<script>\n'+open(here+'sim_core.js').read()+'\n</script>')
t=t.replace('<script>/*UI*/</script>','<script>\n'+open(here+'ui.js').read()+'\n</script>')
open(here+'index.html','w').write(t)
print('built',len(t)//1024,'KB')
