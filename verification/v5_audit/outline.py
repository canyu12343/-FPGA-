import numpy as np
from scipy import ndimage as ndi
def quad(l,r,n,d,height,ex,ey,cen,size,E,fx,debug):
    # Reproject the visible outer edge of each face; scan the strongest contrast line in both views.
    H,W=l.shape
    axes=np.column_stack((ex,ey))@E
    mm=d/abs(n[2])/fx
    def uv(v,right):
        return np.column_stack(((v[:,0]-30*right)*fx/v[:,2]+W/2,v[:,1]*fx/v[:,2]+H/2))
    terms=[]
    def lines(i,sg):
        span=np.linspace(-.38,.38,240)*size[1-i]+cen[1-i]
        base=cen[i]+sg*size[i]/2
        coord=np.arange(-max(12,6*mm),max(12,6*mm),mm/8)+base
        score=np.zeros(len(coord))
        for right,img in enumerate([l,r]):
            h=0 if sg*(30*right*axes[0,i]-base)>0 else height
            anchor=(h-d)*n+span[:,None]*axes[:,1-i]
            A=uv(anchor+base*axes[:,i],right)
            j=int(abs(A[0,1]-A[-1,1])>abs(A[0,0]-A[-1,0]))
            a=np.arange(np.ceil(A[:,j].min()),A[:,j].max(),dtype=int)
            a=a[(a>1)&(a<[W,H][j]-2)]
            line=anchor[[0,-1]][None,:,:]+coord[:,None,None]*axes[:,i]
            proj=uv(line.reshape(-1,3),right).reshape(-1,2,2)
            u,v=proj[:,:,j],proj[:,:,1-j]
            offset=v[:,0,None]+(a-u[:,0,None])*((v[:,1]-v[:,0])/(u[:,1]-u[:,0]))[:,None]
            k=np.floor(offset).astype(int)
            im=img if j else img.T
            k=k.clip(1,im.shape[1]-3)
            grad=np.abs(np.float32(im[a,k+1])-im[a,k])
            # Coherent gradient support along a straight border. No known contrast polarity.
            diff=np.float32(im[a,k+1])-im[a,k]
            contrast=np.abs(diff.mean(axis=1))
            score+=np.minimum(grad,65).mean(axis=1)+contrast
        score=ndi.gaussian_filter1d(score,1.7)
        prior=base if sg*base>=0 else base*(d-.68*height)/(d-height)
        objective=score-.045*np.median(score)*((coord-prior)/max(2.,1.7*mm))**2
        peak=np.argmax(objective)
        terms.append(objective[peak]-np.median(score))
        if debug:print('edge',i,sg,np.round([base,coord[peak],score[peak],np.median(score)],2))
        return coord[peak]
    return np.array([lines(i,1)-lines(i,-1) for i in [0,1]]),sum(terms)



def edgefit(l,r,n,d,height,ex,ey,cen,size,E,fx,debug):
    opts=[]
    for a in np.linspace(-2,2,21):
        t=np.deg2rad(a)
        rot=np.array([[np.cos(t),-np.sin(t)],[np.sin(t),np.cos(t)]])
        s,score=quad(l,r,n,d,height,ex,ey,cen@rot,size,E@rot,fx,False)
        opts.append((score,a,s))
    _,a,s=max(opts,key=lambda a:a[0])
    if debug:print('angle delta',a,'mm',s)
    return s
