'use strict';
const {spawnSync}=require('child_process');
const path=require('path');
const {IMUQuaternion}=require('../quaternion.js');
const executable=process.argv[2]||path.join(__dirname,process.platform==='win32'?'offline_example.exe':'offline_example');
let count=0,maxError=0;
function run(name,commands){
 const js=new IMUQuaternion(),expected=[],lines=[];
 for(const c of commands){
  if(c==='C'){js.calibrate();lines.push('C');continue;}
  const [ms,a,g,alpha]=c,r=js.update({ms,accel:a,gyro:g},alpha);
  expected.push([r?1:0,...(r||[0,0,0]),...js.q,...js.bias,js.cal?1:0]);
  lines.push(['S',ms,...a,...g,alpha].join(' '));
 }
 const result=spawnSync(executable,[],{input:lines.join('\n')+'\n',encoding:'utf8'});
 if(result.error)throw result.error;
 if(result.status!==0)throw Error(name+': executable failed '+result.stderr);
 const actual=result.stdout.trim().split(/\r?\n/).map(l=>l.trim().split(/\s+/).map(Number));
 if(actual.length!==expected.length)throw Error(name+': row count mismatch');
 expected.forEach((row,i)=>row.forEach((v,j)=>{
  const e=Math.abs(v-actual[i][j]);if(!Number.isFinite(e)||e>1e-5)throw Error(`${name}: row ${i}, column ${j}: JS ${v}, C++ ${actual[i][j]}`);
  maxError=Math.max(maxError,e);
 }));
 count+=expected.length;console.log(`PASS ${name}: ${expected.length} updates`);
}
const series=(n,fn)=>Array.from({length:n},(_,i)=>fn(i));
run('stationary',series(200,i=>[i*20,[0,0,1],[0,0,0],.5]));
run('custom Y roll',series(200,i=>[i*20,[-.5,0,Math.sqrt(.75)],[0,0,0],.5]));
run('custom X pitch',series(200,i=>[i*20,[0,.5,Math.sqrt(.75)],[0,0,0],.5]));
run('yaw unwrap and alpha=1',series(1000,i=>[i*20,[0,0,1],[0,0,90],1]));
run('mixed motion and alpha endpoints',series(1500,i=>[i*20,[.3*Math.sin(i*.02),.2*Math.cos(i*.03),.95],[12*Math.sin(i*.01),8*Math.cos(i*.02),20],i<500?0:i<1000?.5:1]));
run('zero acceleration and timing gaps',[[0,[0,0,0],[1,2,3],.5],[20,[0,0,0],[1,2,3],.5],[1000,[0,0,1],[4,5,6],.5],[900,[0,0,1],[4,5,6],.5],[1150,[0,0,1],[4,5,6],.5]]);
run('accepted bias and rejected recalibration',['C',...series(150,i=>[i*20,[0,0,1],[.1,-.2,.3],.5]),...series(100,i=>[3000+i*20,[0,0,1],[.1,-.2,.3],.5]),'C',...series(150,i=>[5000+i*20,[0,0,1],[i%2?10:-10,0,0],.5])]);
console.log(`PASS total: ${count} updates; max absolute numeric difference ${maxError}; tolerance 0.00001`);
