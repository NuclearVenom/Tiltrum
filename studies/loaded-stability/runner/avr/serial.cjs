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
const data=fs.readFileSync("build/replay0.raw"),start=data.subarray(0,14);
for(const mode of ["unverified","bad direction","complete"]){
    const req=board(),init=Buffer.from(start);
    if(mode==="unverified"){
        init[13]=0;
        assert.equal(req("L",init,2)[1],11);
    } else {
        assert.equal(req("L",init,2)[1],1);
        for(let i=0;i<6400;i++){
            const stage=i<1200?2:i<2400?4:i<4400?6:8;
            if([0,1200,2400,4400].includes(i))assert.equal(req("A",Buffer.from([stage,1]),2)[1],stage);
            const k=14+32*i;
            let arr=Buffer.from(data.subarray(k,k+24));
            if(mode==="bad direction")arr.writeFloatLE(-.06);
            const r=req("T",arr,10);
            if(mode==="bad direction"){
                assert.deepEqual(r,Buffer.from([0,0,0,0,0,0,0,0,6,11]));
                break;
            }
            assert.equal(r[8],0);
            assert.equal(r[9],stage+Number([1199,2399,4399,6399].includes(i)));
            for(const h of [0,4])assert.equal(r.readFloatLE(h),data.readFloatLE(k+24+h));
        }
        if(mode==="complete")assert.deepEqual(req("P",Buffer.from([1,1]),15,3000000),data.subarray(data.length-15));
    }
    console.log("UART passed",mode);
}
