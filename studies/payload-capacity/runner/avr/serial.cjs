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
const zero=Buffer.alloc(0);
const data=fs.readFileSync('build/cap_1.raw');
assert.equal(data.length,17+2400*32);
for(const mode of ['bad length','timeout','wrong direction','successful export']){
 const request=board(),value=data.subarray(1,5);
 if(mode==='bad length'){
     assert.equal(request('L',Buffer.alloc(4),1)[0],6);
     assert.equal(request('P',zero,1)[0],6);
 }else{
    assert.equal(request('L',value,1)[0],1);
    assert.equal(request('+',zero,1)[0],2);
    if(mode==='timeout'||mode==='wrong direction'){
        const f=Buffer.alloc(mode==='timeout'?3:24);
        if(f.length===24)f.writeFloatLE(-.06);
        assert.deepEqual(request('T',f,9,18000000),Buffer.from([0,0,0,0,0,0,0,0,6]));
        assert.equal(request('P',zero,1)[0],6);
    }else{
        for(let i=0;i<2400;i++){
            if(i===1200)assert.equal(request('-',zero,1)[0],4);
            const k=17+i*32;
            const reply=request('T',data.subarray(k,k+24),9);
            for(let h of [0,4])assert.equal(reply.readFloatLE(h),data.readFloatLE(k+24+h));
            assert.equal(reply[8],i<1199?2:i===1199?3:i<2399?4:5);
        }
        assert.deepEqual(request('P',zero,7),Buffer.concat([data.subarray(1,7),Buffer.from([5])]));
        const w=Buffer.alloc(2);w.writeUInt16LE(2041);
        const result=request('G',w,5);
        for(let i=0;i<2;i++)assert.equal(result.readUInt16LE(2*i),Math.floor(data[5+i]*2041/100));
        assert.equal(result[4],5);
        console.log('Capacity at 2041 g empty:',result.readUInt16LE(0),result.readUInt16LE(2));
    }
 }
 console.log('UART (250000 baud) test passed:',mode);
}
