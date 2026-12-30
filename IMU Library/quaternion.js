// Body-to-world quaternion, Z up. Ports the supplied CFQuat and rp_from_quat.
(function(root){
const mul=(a,b)=>[a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
const norm=q=>{const n=Math.hypot(...q);return q.map(v=>v/n)},conj=q=>[q[0],-q[1],-q[2],-q[3]];
class IMUQuaternion{
 constructor(){this.q=[1,0,0,0];this.bias=[0,0,0];this.cal=null;this.last=null;this.yaw=0;this.prevYaw=null;this.origin=null;}
 calibrate(){this.cal=[];}
 update(p,alpha){
  let dt=this.last===null?0:(p.ms-this.last)/1000;this.last=p.ms;
  if(dt<0||dt>.25){dt=0;this.prevYaw=null;}
  if(this.cal){this.cal.push(p);if(this.cal.length>=150){const rows=this.cal,mean=[0,1,2].map(i=>rows.reduce((s,r)=>s+r.gyro[i],0)/rows.length),spread=Math.max(...rows.map(r=>Math.hypot(...r.gyro.map((v,i)=>v-mean[i]))));if(spread<1&&Math.hypot(...mean)<5&&rows.every(r=>Math.abs(Math.hypot(...r.accel)-1)<.08)){this.bias=mean;this.biasStatus='Bias estimated from 150 still samples';}else this.biasStatus='Calibration rejected: keep sensor still and retry';this.cal=null;}return null;}
  const g=p.gyro.map((v,i)=>(v-this.bias[i])*Math.PI/180),om=Math.hypot(...g),h=om*dt/2,dq=om>1e-9?[Math.cos(h),...g.map(v=>v*Math.sin(h)/om)]:[1,0,0,0];let q=norm(mul(this.q,dq));
  const an=Math.hypot(...p.accel);
  if(an>1e-6){const v=mul(mul(q,[0,...p.accel.map(x=>x/an)]),conj(q)),n=Math.hypot(v[2],v[1]);if(n>1e-9){const h=.5*(1-alpha)*Math.acos(Math.max(-1,Math.min(1,v[3])));q=norm(mul([Math.cos(h),v[2]/n*Math.sin(h),-v[1]/n*Math.sin(h),0],q));}}
  this.q=q;const up=mul(mul(conj(q),[0,0,0,1]),q),deg=180/Math.PI;
  const heading=Math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]))*deg;
  if(this.origin===null){this.origin=heading;this.yaw=0;}else if(this.prevYaw!==null)this.yaw+=((heading-this.prevYaw+540)%360)-180;
  this.prevYaw=heading;
  return [Math.atan2(-up[1],up[3])*deg,Math.atan2(up[2],Math.hypot(up[1],up[3]))*deg,this.yaw];
 }
}
root.IMUQuaternion=IMUQuaternion;
})(typeof module==='object'?module.exports:window);
