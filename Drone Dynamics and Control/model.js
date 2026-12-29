/* Offline numerical example only. Source: Quadcopter_DynamicsAndControl_Derivation.md §§2–4,6. */
"use strict";
const Base={m:2,L:.1524,Ixx:.0078125,Iyy:.0078125,Izz:.015625,k:.0002,b:.0000002,g:9.81,Kx:.11,Ky:.11,Kv:.5,Kp:50,Kd:5,Kw:5,kpz:.5,kdz:1,tilt:.4,gammaMax:49050,azDown:.3,azUp:.5,alphaRP:40,alphaYaw:.25,dt:.005,seconds:60,xRef:100,yRef:100,zRef:20,x0:0,y0:0,z0:0};
const clip=(x,l,h)=>Math.min(h,Math.max(l,x));
const rad2deg=x=>180*x/Math.PI;
function kinematics(s) {
 const [f,th]=s.slice(6,8), [p,q,r]=s.slice(9,12);
 const cf=Math.cos(f),sf=Math.sin(f),ct=Math.cos(th),st=Math.sin(th);
 if(Math.abs(ct)<.05) throw Error("Euler chart near singularity");
 const d=(q*sf+r*cf)/ct; return [p+st*d,q*cf-r*sf,d];
}
function gyro(s,P) {const [p,q,r]=s.slice(9,12); return [(P.Iyy-P.Izz)*q*r/P.Ixx,(P.Izz-P.Ixx)*p*r/P.Iyy,(P.Ixx-P.Iyy)*p*q/P.Izz];}
function controller(s,P) {
 const [x,y,z,vx,vy,vz,f,t,yaw,p,q,r]=s;
 const tilt=Math.cos(f)*Math.cos(t);
 if(tilt<=.05) throw Error("Outside valid tilt envelope");
 const raw=[-P.Kv*(P.Ky*(P.yRef-y)-vy),P.Kv*(P.Kx*(P.xRef-x)-vx),0];
 const ref=[clip(raw[0],-P.tilt,P.tilt),clip(raw[1],-P.tilt,P.tilt),0];
 const d=kinematics(s), e=[ref[0]-f,ref[1]-t,Math.atan2(Math.sin(-yaw),Math.cos(-yaw))];
 const de=e.map((v,i)=>P.Kp*v-P.Kd*d[i]); const [a,c,h]=de;
 const wr=[a-Math.sin(t)*h,Math.cos(f)*c+Math.cos(t)*Math.sin(f)*h,-Math.sin(f)*c+Math.cos(t)*Math.cos(f)*h];
 const gy=gyro(s,P), al=wr.map((v,i)=>clip(P.Kw*(v-s[9+i])-gy[i],-(i===2?P.alphaYaw:P.alphaRP),i===2?P.alphaYaw:P.alphaRP));
 const azRaw=P.kpz*(P.zRef-z)-P.kdz*vz,az=clip(azRaw,-P.azDown*P.g,P.azUp*P.g);
 const common=P.m*(P.g+az)/(4*P.k*tilt);
 const dx=P.Ixx*al[0]/(2*P.L*P.k),dy=P.Iyy*al[1]/(2*P.L*P.k),dz=P.Izz*al[2]/(4*P.b);
 const u=[common+dx+dz,common+dy-dz,common-dx+dz,common-dy-dz];
 const gamma=u.map(v=>clip(v,0,P.gammaMax));
 return {gamma,speed:gamma.map(Math.sqrt),saturated:u.some((v,i)=>v!==gamma[i]),tiltLimited:raw[0]!==ref[0]||raw[1]!==ref[1],azLimited:az!==azRaw};
}
function plant(s,u,P){
 const [f,t,yaw]=s.slice(6,9), [a,b,c,d]=u;const T=P.k*(a+b+c+d)/P.m;
 const cf=Math.cos(f),sf=Math.sin(f),ct=Math.cos(t),st=Math.sin(t),cy=Math.cos(yaw),sy=Math.sin(yaw);
 const gy=gyro(s,P);
 return [...s.slice(3,6), T*(cy*st*cf+sy*sf),T*(sy*st*cf-cy*sf),T*ct*cf-P.g,...kinematics(s),gy[0]+P.L*P.k*(a-c)/P.Ixx,gy[1]+P.L*P.k*(b-d)/P.Iyy,gy[2]+P.b*(a-b+c-d)/P.Izz];
}
function step(s,u,P,h){
 const add=(a,b,w)=>a.map((v,i)=>v+w*b[i]);
 const k1=plant(s,u,P),k2=plant(add(s,k1,h/2),u,P),k3=plant(add(s,k2,h/2),u,P),k4=plant(add(s,k3,h),u,P);
 return s.map((v,i)=>v+h*(k1[i]+2*k2[i]+2*k3[i]+k4[i])/6);
}
function simulate(P){
 for(const key of Object.keys(Base)) if(!Number.isFinite(P[key])) throw Error("Invalid "+key);
 for(const key of ["m","L","Ixx","Iyy","Izz","k","b","g","dt","seconds","gammaMax"]) if(P[key]<=0) throw Error(key+" must be positive");
 for(const key of ["Kx","Ky","Kv","Kp","Kd","Kw","kpz","kdz","tilt","azDown","azUp","alphaRP","alphaYaw"]) if(P[key]<0) throw Error(key+" must be nonnegative");
 if(P.tilt>=1.2||P.azDown>=1||P.dt>.05||P.seconds/P.dt>250000)throw Error("Input outside numerical model bounds; use dt <= 0.05, angle < 1.2 rad, descent fraction < 1, at most 250,000 steps.");
 let s=[P.x0,P.y0,P.z0,0,0,0,0,0,0,0,0,0],t=0,saturation=0,iterations=0;
 const data=[], sample=Math.max(1,Math.ceil(P.seconds/P.dt/3000));
 try {while(true){
 const u=controller(s,P);
 if(iterations%sample===0||t>=P.seconds) data.push({t,s:s.slice(),speed:u.speed.slice(),saturated:u.saturated});
 if(t>=P.seconds) break;
 const h=Math.min(P.dt,P.seconds-t);if(h<1e-12)break;
 if(u.saturated)saturation++;
 s=step(s,u.gamma,P,h);t+=h;iterations++;
 if(s.some(v=>!Number.isFinite(v)||Math.abs(v)>1e7))throw Error("Numerical divergence");
 }}catch(e){return {data,s,t,saturation,iterations,error:e.message};}
 return {data,s,t,saturation,iterations,error:null};
}
if(typeof module!=="undefined") module.exports={Base,controller,plant,step,simulate};

