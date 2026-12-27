const {CPU,avrInstruction}=require('avr8js');
const fs=require('fs');
const bytes=fs.readFileSync('probe.bin');
const prog=new Uint16Array(16384);
for(let i=0;i<bytes.length;i+=2) prog[i/2]=bytes[i]+(bytes[i+1]||0)*256;
const symbols=fs.readFileSync('probe.sym','utf8').trim().split('\n').map(line=>line.trim().split(/\s+/));
const symbol=name=>symbols.find(r=>r[r.length-1]===name);
const addr=name=>parseInt(symbol(name)[0],16)-0x800000;
const inputs=addr('observations'), outputs=['left','right','mismatch','offsetAngle','offsetRate','weakness','assist'].map(addr);
const marginAddr=addr('reserve'), alarmAddr=addr('alarm'), actionAddr=addr('intervention');
const sizes=[],differences=[];
let warnings=0, mismatch=0, maxMargin=0, maxAction=0;
let lowest=0x8ff;
function run(cpu){
 const start=cpu.cycles;
 while(cpu.progMem[cpu.pc]!==0x9598) {
    avrInstruction(cpu);
    if(cpu.SP<lowest && cpu.SP>=256) lowest=cpu.SP;
    if(cpu.cycles-start>1000000)throw Error('stall');
 }
 cpu.pc++;
 return cpu.cycles-start;
}
for(const path of process.argv.slice(2)){
 const cpu=new CPU(prog,2048);
 run(cpu);
 const data=fs.readFileSync(path,'utf8').trim().split('\n');
 const keys=data.shift().split(',');
 for(const line of data){
    const z=line.split(',').map(Number);
    const args=['filtered','gyro','speed','odom','gyro_z','encoder_yaw'].map(x=>z[keys.indexOf(x)]);
    if(!args.every(Number.isFinite))throw Error("invalid input");
    args.forEach((v,i)=>cpu.dataView.setFloat32(inputs+4*i,v,true));
    sizes.push(run(cpu));
    maxMargin=Math.max(maxMargin,Math.abs(cpu.dataView.getFloat32(marginAddr,true)-z[keys.indexOf('margin')]));
    maxAction=Math.max(maxAction,Math.abs(cpu.dataView.getFloat32(actionAddr,true)-z[keys.indexOf('pressure')]));
    warnings+=cpu.data[alarmAddr];
    mismatch+=Number(cpu.data[alarmAddr]!==z[keys.indexOf('warning')]);
    ['left','right','bhat','tilt_offset','offset_rate','weak','assist'].forEach((k,i)=>differences.push(Math.abs(cpu.dataView.getFloat32(outputs[i],true)-z[keys.indexOf(k)])));
 }
}
sizes.sort((x,y)=>x-y);
const n=sizes.length;
if(!n || !differences.every(Number.isFinite))throw Error('invalid replay');
console.log(JSON.stringify({
 samples:n,controller_bytes:parseInt(symbol('controller')[1],16),
 stack_bytes_observed:0x8ff-lowest, median_cycles:sizes[Math.floor(n*.5)],
 p99_cycles:sizes[Math.floor(n*.99)],max_cycles:sizes[n-1],
 max_us_at_16MHz:sizes[n-1]/16,peak_period_fraction:sizes[n-1]/80000,
 warning_ticks:warnings,warning_mismatches:mismatch,max_margin_error:maxMargin,max_intervention_error:maxAction,
 max_abs_output_error:differences.reduce((a,b)=>Math.max(a,b),0),deadline_misses:sizes.filter(x=>x>=80000).length
},null,2));
if(mismatch || maxMargin>1e-4 || maxAction>1e-4 || differences.some(x=>x>1e-4) || sizes[n-1]>=80000) process.exitCode=1;
