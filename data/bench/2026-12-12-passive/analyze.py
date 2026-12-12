import re,sys,collections,statistics
import gzip
L=[l.rstrip('\n') for l in gzip.open('console.log.gz','rt',encoding='latin1')]
ts=lambda l: float(l.split(' ',1)[0])
t0=ts(L[0]); t1=ts(L[-1]); print('dur',t1-t0,'lines',len(L))
txt='\n'.join(L)
print('BOOT',len(re.findall(r'\$BOOT|\$EV:\d+,BOOT|Booting Zephyr|\*\*\* Booting',txt)))
ev=collections.Counter(m for m in re.findall(r'\$EV:\d+,([A-Z0-9_]+)',txt)); print(ev)
for k in ['SNS_OFF','I2C_REC','SNS_REC']: pass
print('i2c stuck',len(re.findall(r'I2C1 stuck',txt)))
print('log lvl',collections.Counter(re.findall(r'<(err|wrn|inf|dbg)> (\w+):',txt)))
# stalls: I2C_REC times (host)
st=[ts(l) for l in L if ',I2C_REC,' in l]
d=[b-a for a,b in zip(st,st[1:])]; print('stalls',len(st),'intervals',[round(x) for x in d])
print('mean interval', (t1-t0)/max(len(st),1))
rec=[]
for m in re.finditer(r'\$EV:(\d+),SNS_REC,state=start',txt):
    s=int(m.group(1)); e=re.search(r'\$EV:(\d+),SNS_REC,state=end,ok=(\d)',txt[m.end():])
    if e: rec.append(int(e.group(1))-s)
print('rec ms',rec)
rms=[int(x) for x in re.findall(r'restart_ms=(\d+)',txt)]; print('restart_ms n',len(rms),min(rms),statistics.mean(rms),max(rms))
by=collections.defaultdict(list)
for i,x in re.findall(r'VL53L0X\[(\d)\] restart OK .*?restart_ms=(\d+)',txt): by[i].append(int(x))
for i in sorted(by): print(' s',i,min(by[i]),max(by[i]),len(by[i]))
print('online', collections.Counter(re.findall(r'online=(\d)',txt)))
# CSV rows
rows=[]
for l in L:
    m=re.match(r'[\d.]+ (\d+),(\d+),(\d+),(\d+),(\d+),(\d+),(\d+),(-?\d+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+)$',l)
    if m: rows.append([float(x) for x in m.groups()])
print('csv rows',len(rows))
n=len(rows)
for i in range(6):
    c=sum(1 for r in rows if r[1+i]==9999); print('s%d 9999 %.1f%%'%(i,100*c/n))
gaps=[b[0]-a[0] for a,b in zip(rows,rows[1:])]
print('csv dt',collections.Counter(int(g) for g in gaps).most_common(8)); big=[(rows[i][0],g) for i,g in enumerate(gaps) if g>200]; print('gaps>200',len(big),big[:20])
print('yaw/hdg first,last',rows[0][-2:],rows[-1][-2:],'heading drift',rows[-1][-1]-rows[0][-1])
print('steer/speed/target nonzero',sum(1 for r in rows if r[7] or r[8] or r[9]))
print('batt',re.findall(r'\$BAT:[\d.]+|BAT_CUTOFF[^\n]*',txt)[:10])
print('imu ev',re.findall(r'\$EV:\d+,IMU[^\n]*',txt)[:5],'wdt',re.findall(r'(?i)[^\n]*(watchdog|wdt)[^\n]*',txt)[:3])
print('wifi events',collections.Counter(re.findall(r'\$EV:\d+,(?:WIFI|WS|ESP)[A-Z_]*',txt)))
print('other $',collections.Counter(re.findall(r'\$([A-Z0-9]+)[:,]',txt)))
