import sys,pickle
D=pickle.load(open(sys.argv[1],'rb')); base=D['base']; t=int(sys.argv[2],16)-base
for f,l in D['frefs'].items():
    for (rva,tg,k) in l:
        if tg==t: print(hex(f+base),hex(rva+base),k)
