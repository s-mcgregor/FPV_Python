// Web Serial is opened only after an explicit click and physical-isolation confirmation.
let imuPort, imuReader, imuClosing=false;
window.liveMode=false;
window.addEventListener('DOMContentLoaded',()=>{
 const status=document.getElementById('connection');
 window.disconnectIMU=async()=>{imuClosing=true;window.liveMode=false;try{if(imuReader)await imuReader.cancel();}catch{};location.href='index.html';};
 document.getElementById('disconnectIMU').onclick=window.disconnectIMU;
 document.getElementById('connectIMU').onclick=async()=>{
  if(imuPort)return;
  if(!navigator.serial){status.textContent='UNAVAILABLE · Open in desktop Edge or Chrome with Web Serial support. Demo continues.';return;}
  if(!confirm('Confirm the Pico and GY-521 are physically isolated from all motors and actuators. Only USB and IMU GP26/GP27 wiring may be connected.'))return;
  try{
   imuPort=await navigator.serial.requestPort();await imuPort.open({baudRate:115200});
   window.liveMode=true;window.clearIMU();
   document.querySelectorAll('small,.readings,.scene-caption,footer').forEach(el=>{if(/synthetic|scripted|no live sensor/i.test(el.textContent))el.textContent='LIVE USB mode · sensor measurements; fixed plot scales';});
   document.querySelectorAll('h2').forEach(el=>{el.textContent=el.textContent.replace('· demo','· USB');});
   document.querySelector('.scene').setAttribute('aria-label','USB sensor orientation illustration');
   document.querySelector('.badge').textContent='LIVE MODE · WAITING FOR MEASUREMENTS';
   document.getElementById('status').textContent='WAITING · USB sensor';
   document.getElementById('roll').textContent=document.getElementById('pitch').textContent=document.getElementById('yaw').textContent='—';
   status.textContent='CONNECTED · waiting for valid sensor packets';
   imuReader=imuPort.readable.getReader();let buffer='',last=0;
   const watchdog=setInterval(()=>{if(window.liveMode&&Date.now()-last>1500){status.textContent='STALE / WAITING · no recent measurements';document.querySelector('.badge').textContent='LIVE MODE · NO RECENT DATA';}},500);
   try{while(!imuClosing){const {value,done}=await imuReader.read();if(done)break;buffer+=new TextDecoder().decode(value);if(buffer.length>16000)buffer='';let n;while((n=buffer.indexOf('\n'))>=0){let line=buffer.slice(0,n);buffer=buffer.slice(n+1);try{let p=JSON.parse(line);if(p.type!=='imu'||!Number.isFinite(p.ms)||!['accel','gyro'].every(k=>Array.isArray(p[k])&&p[k].length===3&&p[k].every(Number.isFinite)))continue;last=Date.now();window.acceptIMU(p);status.textContent='LIVE · valid USB measurements received';document.querySelector('.badge').textContent='LIVE · USB GY-521';}catch{}}}}finally{clearInterval(watchdog);imuReader.releaseLock();await imuPort.close();}
   status.textContent='DISCONNECTED · last readings frozen; return to demo to restart';
  }catch(e){status.textContent='USB unavailable: '+e.message+' · no live data claimed';}
 };
});
