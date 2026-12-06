"""Supervised empty-plate test only. Inject constant software test points."""
from probe_link import *
import csv
import winsound
assert sys.argv[1:]==['--empty-confirmed']
A=np.array([[-.233,.973],[-.975,-.223]])
with Probe() as b,open('empty-'+str(int(time.time()))+'.csv','x',newline='') as f:
    w=csv.writer(f);w.writerow(['axis','direction','X_us','Y_us'])
    for j in range(2):
        for _ in range(j+1):winsound.Beep(800,150);time.sleep(.1)
        for sign in [1,-1,1,-1]:
            assert b.status()[7:10]==[1382,1323,17]
            n=b.load([(0,np.zeros((15,2),int))])
            delta=-np.eye(2)[j]*sign*16 + [2.5,.8]
            xy=np.rint(10*np.linalg.solve(A,delta))
            assert np.linalg.norm(xy)<195
            try:
                b.send(packet(4,n,0x4250,1)+packet(5,n+1,*xy));n+=2
                start=time.monotonic()
                while time.monotonic()-start<1:
                    time.sleep(.036)
                    r=b.status();assert r[3]&16 and r[9]==17
                    w.writerow([j,sign,*r[7:9]])
                    assert abs(r[7]-1382)<=34 and abs(r[8]-1323)<=34
                    b.send(packet(5,n,*xy));n+=1
                print(j,sign,r[7:10])
            finally:
                time.sleep(.008);b.send(packet(0,0));time.sleep(.48)
        time.sleep(.6)
    print(b.status()[7:10])
