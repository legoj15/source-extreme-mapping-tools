import sys,pickle
D=pickle.load(open(sys.argv[1],'rb')); base=D['base']; c=int(sys.argv[2],16)-base
for k in range(0,0x70):
    for f in sorted(D['refs'].get(c+k,())):
        print('+%#x'%k, hex(f+base))
