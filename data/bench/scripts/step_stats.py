import sys
rows=[l.split(' ',1)[1].strip() for l in open(sys.argv[1]) if '$D1:' in l]
d=[r[4:].split(',') for r in rows]; d=[x for x in d if x[1]=='MANUAL']
if not d: print('no MANUAL rows'); sys.exit()
t0=int(d[0][0]); pk=max(float(x[5]) for x in d); tpk=next(int(x[0])-t0 for x in d if float(x[5])==pk)
first=next((int(x[0])-t0 for x in d if float(x[5])>0.05),None)
print('move at',first,'ms peak',pk,'at',tpk,'ms dur',int(d[-1][0])-t0,'ms last speed',d[-1][5],'esc',d[-1][4],'I',d[-1][9])
