const {CPU,avrInstruction}=require('avr8js');
const fs=require('fs'), zlib=require('zlib');
const name=process.argv[2], base='../build/avr/'+name;
const bytes=fs.readFileSync(base+'.bin'), prog=new Uint16Array(16384);
for(let i=0;i<bytes.length;i+=2) prog[i/2]=bytes.readUInt16LE(i);
const symbols=fs.readFileSync(base+'.sym','utf8').trim().split('\n').map(line=>line.trim().split(/\s+/));
const symbol=name=>symbols.find(r=>r.at(-1)===name);
const addr=name=>parseInt(symbol(name)[0],16)-0x800000;
const raw=name==='native';
const input=addr('input'),output=addr('output'),profile=symbol('payload')?addr('payload'):0,status=addr('status');
let stack=0,boot=0,errs=0,maxerr=0,parity=0;
const counts=[];
function run(cpu,init){
 const start=cpu.cycles;
 while(cpu.progMem[cpu.pc]!==0x9598) {
    avrInstruction(cpu);
    if(cpu.SP>=256) {
        const used=0x8ff-cpu.SP;
        if(init)boot=Math.max(boot,used);else stack=Math.max(stack,used);
    }
    if(cpu.cycles-start>1000000)throw Error('stall');
 }
 cpu.pc++;
 return cpu.cycles-start;
}
for(const path of process.argv.slice(3)){
 const cpu=new CPU(prog,2048), buf=zlib.gunzipSync(fs.readFileSync(path));
 run(cpu,true);
 const nbytes=['single','onefit','commission1'].includes(name)?4:['four','fourfit','commission4'].includes(name)?16:0;
 if(name==='single'||name==='four'){
    for(let j=0;j<nbytes;j++)cpu.data[profile+j]=buf[j+1];
 }
 run(cpu,true);
 if(cpu.data[status])throw Error('load rejected');
 if((buf.length-17)%32!==0)throw Error('truncated input');
 for(let k=17;k<buf.length;k+=32){
    if(raw) for(let j=0;j<6;j++){
       const x=buf.readFloatLE(k+4*j)*8192;
       const q=Math.floor(Math.abs(x)+.5)*Math.sign(x);
       cpu.dataView.setInt16(input+j*2,Math.max(-32767,Math.min(32767,q)),true);
    } else for(let j=0;j<24;j++)cpu.data[input+j]=buf[k+j];
    counts.push(run(cpu,false));
    for(let j=0;j<2;j++){
        const got=raw?cpu.dataView.getInt16(output+2*j,true)/8192:cpu.dataView.getFloat32(output+4*j,true);
        const diff=Math.abs(got-buf.readFloatLE(k+24+4*j));
        if(!Number.isFinite(diff)||diff>1.e-5)errs++;
        maxerr=Math.max(diff,maxerr);
    }
 }
 if(cpu.data[status]!==buf[0])throw Error('acceptance differs from desktop');
 for(let j=0;j<nbytes;j++)if(cpu.data[profile+j]!==buf[j+1])throw Error('profile bytes differ from desktop');
 parity++;
}
counts.sort((a,b)=>a-b);
const n=counts.length,max=counts.at(-1);
const report={name,files:parity,samples:n,objectBytes:parseInt(symbol('robot')[1],16),stackObserved:stack,setupStackObserved:boot,
   medianUs:counts[Math.floor(n*.50)]/16,p99Us:counts[Math.floor(n*.99)]/16,maxUs:max/16,
   discrepantOutputs:errs,maxAbsError:maxerr,overruns:{}};
for(const extra of [0,500,1000,1500,2000,2500,3000,3500,4000])report.overruns[extra]=counts.filter(v=>v+16*extra>80000).length;
console.log(name,n,report.medianUs,report.maxUs,errs,report.objectBytes);
fs.writeFileSync('../results/avr_'+name+'.json',JSON.stringify(report,null,2)+'\n');
if(!n||errs||max>80000)process.exitCode=1;
