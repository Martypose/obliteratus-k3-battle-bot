// Competitive Armor controller: objective deployment, focused direct fire and pathfinding.
const FP=65536, FULL=4096;
const DRAFT=["mbt","mbt","mbt"];
let R,M,S,navs,memory,backoff,lastSeen=-1000;
const tile=v=>Math.floor(v/FP), centre=t=>t*FP+FP/2;
const len=(x,y)=>Math.hypot(x,y);
const dist=(a,b)=>len(a.x-b.x,a.y-b.y);
const angle=(x,y)=>Math.round(Math.atan2(y,x)*FULL/(2*Math.PI))&(FULL-1);
const adiff=(a,b)=>{let d=(b-a)&(FULL-1);return d>2048?d-FULL:d;};
const clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
function pass(x,y){return x>=0&&y>=0&&x<M.width&&y<M.height&&(R.terrainSpeed[M.terrain[y*M.width+x]]??0)>0;}
function nearestPass(x,y){if(pass(x,y))return[x,y];for(let r=1;r<20;r++)for(let dy=-r;dy<=r;dy++)for(let dx=-r;dx<=r;dx++){if(Math.max(Math.abs(dx),Math.abs(dy))!==r)continue;if(pass(x+dx,y+dy))return[x+dx,y+dy];}return[x,y];}
function findPathBFS(a,b){
 const w=M.width,start=a[1]*w+a[0],end=b[1]*w+b[0];if(start===end)return[];const prev=new Int32Array(w*M.height).fill(-1);prev[start]=start;const q=[start];
 for(let qi=0;qi<q.length&&prev[end]<0;qi++){const i=q[qi],x=i%w,y=(i-x)/w;for(let dy=-1;dy<=1;dy++)for(let dx=-1;dx<=1;dx++){if(!dx&&!dy)continue;const nx=x+dx,ny=y+dy,j=ny*w+nx;if(!pass(nx,ny)||prev[j]>=0)continue;if(dx&&dy&&(!pass(nx,y)||!pass(x,ny)))continue;prev[j]=i;q.push(j);}}
 if(prev[end]<0)return[];const path=[];for(let i=end;i!==start;i=prev[i])path.push([i%w,(i-i%w)/w]);return path.reverse();
}
function findPath(a,b){
 const w=M.width,h=M.height,N=w*h,start=a[1]*w+a[0],end=b[1]*w+b[0];if(start===end)return[];
 const gs=new Int32Array(N).fill(1073741823),fs=new Int32Array(N),from=new Int32Array(N).fill(-1),closed=new Uint8Array(N),heap=[];
 const heuristic=i=>{const x=i%w,y=(i-x)/w,dx=Math.abs(x-b[0]),dy=Math.abs(y-b[1]);return 10*Math.max(dx,dy)+4*Math.min(dx,dy);};
 const less=(i,j)=>fs[i]<fs[j]||fs[i]===fs[j]&&i<j;
 const push=i=>{heap.push(i);let k=heap.length-1;while(k>0){const p=(k-1)>>1;if(!less(heap[k],heap[p]))break;const t=heap[k];heap[k]=heap[p];heap[p]=t;k=p;}};
 const pop=()=>{const top=heap[0],last=heap.pop();if(heap.length){heap[0]=last;let k=0;for(;;){const l=2*k+1,r=l+1;let m=k;if(l<heap.length&&less(heap[l],heap[m]))m=l;if(r<heap.length&&less(heap[r],heap[m]))m=r;if(m===k)break;const t=heap[k];heap[k]=heap[m];heap[m]=t;k=m;}}return top;};
 gs[start]=0;fs[start]=heuristic(start);push(start);
 while(heap.length){const i=pop();if(closed[i])continue;closed[i]=1;if(i===end)break;const x=i%w,y=(i-x)/w,hi=M.heights[i];
  for(let dy=-1;dy<=1;dy++)for(let dx=-1;dx<=1;dx++){if(!dx&&!dy)continue;const nx=x+dx,ny=y+dy;if(!pass(nx,ny))continue;const j=ny*w+nx;if(closed[j])continue;if(dx&&dy&&(!pass(nx,y)||!pass(x,ny)))continue;
   const terrain=M.terrain[j],speed=R.terrainSpeed[terrain]??0;let step=speed>FP?8:terrain===1?16:10;step+=6*Math.abs(M.heights[j]-hi);if(dx&&dy)step=Math.trunc(step*7/5);const ng=gs[i]+step;
   if(ng<gs[j]){gs[j]=ng;fs[j]=ng+heuristic(j);from[j]=i;push(j);}
  }
 }
 if(from[end]<0)return[];const path=[];for(let i=end;i!==start;i=from[i])path.push([i%w,(i-i%w)/w]);return path.reverse();
}
class Nav{
 constructor(){this.path=[];this.goal=null;this.age=99;this.stuck=0;}
 next(u,gx,gy){
  let g=nearestPass(tile(gx),tile(gy)), here=[tile(u.x),tile(u.y)];this.age++;this.stuck=u.blocked?this.stuck+1:0;
  if(!this.goal||Math.max(Math.abs(this.goal[0]-g[0]),Math.abs(this.goal[1]-g[1]))>=2||this.age>35||(u.blocked&&this.age>8)){
   this.goal=g;this.age=0;this.path=M.family==='bridge'?findPathBFS(here,g):findPath(here,g);
  }
  while(this.path.length&&this.path[0][0]===here[0]&&this.path[0][1]===here[1])this.path.shift();
  const w=this.path[0]||g;return{wp:[centre(w[0]),centre(w[1])],stuck:this.stuck};
 }
}
function drive(u,g){const n=navs.get(u.id).next(u,g[0],g[1]),want=angle(n.wp[0]-u.x,n.wp[1]-u.y),d=adiff(u.heading,want),spec=R.units[u.kind];
 const b=backoff.get(u.id);if(b&&u.tick<b.until)return{throttle:-Math.round(FP*.7),steer:b.steer};
 if(n.stuck>2){const steer=(u.id&1)?FP:-FP;backoff.set(u.id,{until:(u.tick||0)+14,steer});return{throttle:-Math.round(FP*.7),steer};}
 return{steer:clamp(Math.round(d*FP/Math.max(1,spec.turnRate)),-FP,FP),throttle:Math.abs(d)>512?Math.round(FP*.15):Math.abs(d)>256?Math.round(FP*.5):FP};
}
function objective(u,obs){let best=null,bs=-1e30;for(const o of obs||[]){const d=dist(u,o)/FP;let score=o.weight*12-d;if(o.weight>=3)score+=80;if(o.owner===S&&o.state==='held')score-=25;if(score>bs){bs=score;best=o;}}return best;}
function visibleTarget(u,cs){let best=null,bs=1e30;for(const c of cs){let d=dist(u,c)/FP;if(c.kind==='drone'&&R.units[u.kind].gun.antiAir===false)d+=100;if(c.kind==='drone'&&R.units[u.kind].gun.antiAir)d-=8;if(c.kind==='mbt'||c.kind==='missile')d-=10;if(c.kind==='scout')d+=3;if(c.hpFrac<32768)d-=5;if(d<bs){bs=d;best=c;}}return best;}
function friendlyBlock(u,t,units){const dx=t.x-u.x,dy=t.y-u.y,l2=dx*dx+dy*dy;if(l2<=0)return false;for(const a of units){if(!a.alive||a.id===u.id||R.units[a.kind].air)continue;const q=((a.x-u.x)*dx+(a.y-u.y)*dy)/l2;if(q<=0||q>=1)continue;const px=u.x+q*dx,py=u.y+q*dy;if(len(a.x-px,a.y-py)<FP*(M.family==='nature'?0.9:0.8))return true;}return false;}
globalThis.controller={
 draft(h){return h.draft?DRAFT.filter(k=>h.draft.roster.includes(k)):undefined;},
 hello(h){R=h.rules;M=h.map;S=h.side;navs=new Map(h.units.map(u=>[u.id,new Nav()]));memory=new Map();backoff=new Map();for(const u of h.units){const n=navs.get(u.id),ob=objective(u,h.objectives);if(ob)n.next(u,ob.x,ob.y);n.age=M.family==='bridge'?-1:M.family==='city'?u.id%35:0;}}, 
 tick(o){
  for(const c of o.contacts){memory.set(c.id,{c,t:o.tick});lastSeen=o.tick;}for(const [id,m]of memory)if(o.tick-m.t>400)memory.delete(id);
  const out=[];
  for(const u0 of o.units){if(!u0.alive)continue;const u={...u0,tick:o.tick},s=R.units[u.kind],order={id:u.id};let live=visibleTarget(u,o.contacts),target=live,d=live?dist(u,live):Infinity;
   if(!target){let bd=Infinity;for(const m of memory.values()){const dd=dist(u,m.c);if(dd<bd){bd=dd;target=m.c;d=dd;}}}
   let goal=null;
   // Dodge incoming artillery.
   for(const inc of o.incoming||[]){if(len(inc.x-u.x,inc.y-u.y)<FP*5&&inc.ticks<35){const a=angle(u.x-inc.x,u.y-inc.y);goal=[u.x+Math.round(Math.cos(a/FULL*2*Math.PI)*FP*7),u.y+Math.round(Math.sin(a/FULL*2*Math.PI)*FP*7)];break;}}
   const ob=objective(u,o.objectives);
   if(!goal&&live){
    const range=s.gun.maxRange||s.secondary?.maxRange||0,selfVisible=live.seenBy.includes(u.id);
    if(u.kind==='drone'){if(d<s.sensorRange*.55)goal=[u.x*2-live.x,u.y*2-live.y];else if(d>s.sensorRange*.85)goal=[live.x,live.y];}
    else if(u.kind==='scout'){if(d<FP*10)goal=[u.x*2-live.x,u.y*2-live.y];else if(d>range*.9)goal=[live.x,live.y];}
    else if(s.gun.lockTicks){if(d<s.gun.minRange+FP*4)goal=[u.x*2-live.x,u.y*2-live.y];else if(d>s.gun.maxRange*.9)goal=[live.x,live.y];}
    else if(d>range*(M.family==='bridge'?0.8:0.9)||!selfVisible)goal=[live.x,live.y];
   }
   if(!goal&&target&&!live&&o.tick-lastSeen<180)goal=[target.x,target.y];
   if(!goal&&ob)goal=[ob.x,ob.y];
   if(M.family!=='bridge'&&live&&s.gun.mode==='direct'&&d<=s.gun.maxRange&&live.seenBy.includes(u.id)&&friendlyBlock(u,live,o.units)){
    const dx=live.x-u.x,dy=live.y-u.y,ll=Math.max(1,len(dx,dy)),sgn=(u.id&1)?1:-1;goal=[u.x+Math.round(-dy/ll*FP*5)*sgn,u.y+Math.round(dx/ll*FP*5)*sgn];
   }
   if(goal&&o.canMove)Object.assign(order,drive(u,goal));
   // Keep hull and weapon oriented toward an immediate threat while halted.
   if(live&&s.gun.mode==='direct'&&d<=s.gun.maxRange){
    const flight=Math.max(1,Math.round(d/Math.max(1,s.gun.shellSpeed))),rad=live.heading/FULL*2*Math.PI;
    const tx=Math.round(live.x+Math.cos(rad)*live.speed*flight),ty=Math.round(live.y+Math.sin(rad)*live.speed*flight);
    order.aimAt=[tx,ty];const aim=angle(tx-u.x,ty-u.y),aimed=Math.abs(adiff(u.turret,aim))<=Math.max(2,s.gun.aimTolerance);
    if(s.fixedGun){const hd=adiff(u.heading,aim);order.steer=clamp(Math.round(hd*FP/Math.max(1,s.turnRate)),-FP,FP);if(Math.abs(hd)>100)order.throttle=0;}
    if(u.reload===0&&u.ammo!==0&&aimed&&live.seenBy.includes(u.id)&&Math.abs(u.speed)<FP*.03&&!friendlyBlock(u,live,o.units))order.fire=true;
   }else if(live&&s.gun.lockTicks){if(d>=s.gun.minRange&&d<=s.gun.maxRange){order.target=live.id;order.aimAt=[live.x,live.y];if(u.lockTicks>=s.gun.lockTicks&&u.reload===0&&u.ammo!==0)order.fire=true;}}
   else if(live&&s.gun.mode==='indirect'&&u.reload===0&&u.ammo!==0&&d>=s.gun.minRange&&d<=s.gun.maxRange)order.fire=[live.x,live.y];
   else if(live&&s.secondary&&d<=s.secondary.maxRange){const a=angle(live.x-u.x,live.y-u.y),hd=adiff(u.heading,a);order.steer=clamp(Math.round(hd*FP/Math.max(1,s.turnRate)),-FP,FP);if(Math.abs(hd)<=s.secondary.aimTolerance&&u.reload2===0)order.fire=true;}
   else if(target)order.aimAt=[target.x,target.y];
   out.push(order);
  }
  return{units:out};
 }
};

