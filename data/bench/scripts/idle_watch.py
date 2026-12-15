import serial,time,sys
dur=float(sys.argv[1]); out=open(sys.argv[2],'wb')
s=serial.Serial('/dev/ttyACM0',115200,timeout=0.1); s.write(b'$DBG:2\n')
end=time.time()+dur; boots=0
while time.time()<end:
    b=s.read(8192)
    if b:
        out.write(b); out.flush()
        if b'$BOOT:READY' in b:
            boots+=1; time.sleep(0.5); s.write(b'$DBG:2\n')
s.write(b'$DBG:0\n'); print('boots seen', boots)
