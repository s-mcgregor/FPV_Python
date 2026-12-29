// Generate synthetic controller parity fixtures from the existing JS reference.
'use strict';
const {Base,controller}=require('./model');
const zero=Array(12).fill(0), origin={xRef:0,yRef:0,zRef:0};
const cases=[
 ['hover',zero,origin],
 ['default',zero,{}],
 ['forward',zero,{...origin,xRef:1}],
 ['lateral',zero,{...origin,yRef:1}],
 ['descending',[1,2,8,.3,-.4,2,.1,-.2,.3,.03,-.04,.02],origin],
 ['wrapped_yaw',[0,0,0,0,0,0,.1,-.1,3.5,.2,-.3,.1],origin],
 ['custom_mass',[2,-3,1,.9,-.5,.2,.2,-.2,.8,.4,.3,-.1],{m:2.7,xRef:3,yRef:-1,zRef:2,gammaMax:30000}],
 ['clipped',zero,{gammaMax:1000}],
 ['invalid_tilt',[0,0,0,0,0,0,1.56,0,0,0,0,0],origin]
];
for(const [name,s,overrides] of cases){
 const P={...Base,...overrides}, inputs=[name,...s,P.m,P.xRef,P.yRef,P.zRef,P.gammaMax];
 try {const r=controller(s,P); console.log([...inputs,'ok',...r.gamma,...r.speed,+r.saturated,+r.tiltLimited,+r.azLimited].join(' '));}
 catch(e){console.log([...inputs,'error'].join(' '));}
}
