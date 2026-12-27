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
const empty=Buffer.alloc(0);
for(const mode of ['reject','timeout','approve']){
 const request=board();
 assert.deepEqual(request('F',empty,1),Buffer.from([1]));
 assert.deepEqual(request('R',empty,2),Buffer.from([0,1]));
 if(mode==='reject'){
    let frame=Buffer.alloc(24);frame.writeFloatLE(.13,12);
    assert.equal(request('T',frame,9)[8],1);
    assert.deepEqual(request('R',empty,2),Buffer.from([1,1]));
    frame.writeFloatLE(.20,0);
    assert.deepEqual(request('T',frame,9),Buffer.from([0,0,0,0,0,0,0,0,7]));
    assert.deepEqual(request('P',empty,1),Buffer.from([7]));
    assert.deepEqual(request('F',empty,1),Buffer.from([7]));
 }else if(mode==='timeout'){
    assert.deepEqual(request('T',Buffer.alloc(3),9,18000000),Buffer.from([0,0,0,0,0,0,0,0,7]));
 }else{
    const data=fs.readFileSync(process.argv[2]);
    assert.equal(data.length,17+4400*32);
    for(let i=0;i<4400;i++){
        if(i===2000)assert.equal(request('+',empty,1)[0],3);
        if(i===3200)assert.equal(request('-',empty,1)[0],5);
        const k=17+32*i;
        const out=request('T',data.subarray(k,k+24),9);
        for(let h of [0,4])assert(out.readFloatLE(h)===data.readFloatLE(k+24+h),'wheel mismatch, frame '+i);
        assert.equal(out[8],i<1999?1:i===1999?2:i<3199?3:i===3199?4:i<4399?5:6);
    }
    assert.deepEqual(request('R',empty,2),Buffer.from([1,6]));
    assert.deepEqual(request('P',empty,5),Buffer.concat([data.subarray(1,5),Buffer.from([6])]));
 }
 console.log('Simulated Uno serial test at 250000 baud',mode,'passed');
}
