// Run the linked Arduino serial sketch, including UART and Timer0 peripherals.
// The host advances request-by-request so any real overrun invalidates the test.
const fs=require('fs'),assert=require('node:assert/strict');
const {CPU,avrInstruction,AVRUSART,usart0Config,AVRTimer,timer0Config}=require('avr8js');
const file=fs.readFileSync("build/uno/serial.bin"), prog=new Uint16Array(16384);
for(let i=0;i<file.length;i+=2)prog[i>>1]=file.readUInt16LE(i);
function board(){
 const cpu=new CPU(prog,2048);
 const uart=new AVRUSART(cpu,usart0Config,16000000);
 const timer=new AVRTimer(cpu,timer0Config);
 let result=[];
 uart.onByteTransmit=v=>result.push(v);
 function step(){avrInstruction(cpu);cpu.tick();}
 function run(cycles){const finish=cpu.cycles+cycles;while(cpu.cycles<finish)step();}
 run(180000);
 assert(uart.rxEnable&&uart.txEnable);assert.equal(uart.baudRate,250000);
 return (op,frame,bytes,timeout=180000)=>{
    result=[];
    for(const byte of Buffer.concat([Buffer.from(op),frame])){
       assert(uart.writeByte(byte));run(640);while(uart.rxBusy)step();
    }
    const deadline=cpu.cycles+timeout;
    while(result.length<bytes&&cpu.cycles<deadline)step();
    run(720);
    assert.equal(result.length,bytes,'missing response to '+op);
    return Buffer.from(result);
 };
}
const data=fs.readFileSync('build/move2.raw');
const bytes=(...v)=>Buffer.from(v);
const req=board();
const profile=data.subarray(0,4);
assert.equal(req("L",profile,1)[0],3);
for(let k=4;k<data.length;k+=44){
   const brake=data.readFloatLE(k+32)>0;
   const v=req(brake?"B":"D",data.subarray(k,k+(brake?24:32)),9);
   assert.ok(brake?v[8]===2:(v[8]===1||v[8]===4));
   assert.equal(v.readFloatLE(0),data.readFloatLE(k+36));
   assert.equal(v.readFloatLE(4),data.readFloatLE(k+40));
}
console.log("Motion and controlled stop verified", (data.length-4)/44,"ticks");
const x=board();
assert.equal(x("L",profile,1)[0],3);
const fresh=Buffer.alloc(32);fresh.writeFloatLE(.25,24);
assert.equal(x("D",fresh,9)[8],1);
for(let i=1;i<=30;i++){
   const m=x("T",Buffer.alloc(24),9);
   if(i===30)assert.equal(m[8],3);else assert.notEqual(m[8],3);
}
let bad=Buffer.alloc(24);bad.writeFloatLE(NaN);
assert.deepEqual(x("T",bad,9),bytes(0,0,0,0,0,0,0,0,5));
assert.deepEqual(x("D",fresh,9),bytes(0,0,0,0,0,0,0,0,5));
assert.equal(x("X",bytes(),1)[0],0);
console.log("Stale command, NaN, latched failure and disarm verified");
