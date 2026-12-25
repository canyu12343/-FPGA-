"""Check derivatives, view identity exclusion and incidence rank without labels."""
from train_io import require,sys,ROOT,sha,Path,SIM,OUT,store
from two_pose_trial import groups
from geometry_v10.multiview import np,solve,start,view,project,coupled

def check(parent):
    checks=[]
    for pair in groups(parent):
        if pair[0][0] not in ("carton_028.npz","white_030.npz"):continue
        v=[n[2] for n in pair]
        require(solve(v).get("reason")=="unlinked_views","authorized by default")
        require(solve([v[0],v[0]],same_upright_object=True).get("reason")=="duplicate_packet","duplication")
        obs=[view(a,"adaptive") for a in v]
        try:start(obs[0],obs[0])
        except ValueError as ex:require(str(ex)=="redundant_view","unexpected rejection")
        else:raise RuntimeError("unidentifiable pair")
        q,u=start(*obs)
        maps=[project(i,x) for i,x in enumerate(obs)]
        def local(z):return coupled(z,obs,maps)
        a=local(q)
        unit=u*1e-4
        numeric=np.array([(local(q+d)["loss"]-local(q-d)["loss"])/(2*unit[i]) for i,d in enumerate(np.diag(unit))])
        rel=np.abs(numeric-a["g"])/np.maximum(1.,abs(numeric))
        print(pair[0][0],rel,flush=True)
        require(np.max(rel)<.005 and np.min(np.linalg.eigvalsh(a["H"]))>0,"bad likelihood")
        direct,reverse=[solve(p,same_upright_object=True) for p in (v,v[::-1])]
        for r in (direct,reverse):require(r["state"]=="diagnostic" and not r["field_verified"],"bad resolution")
        for x,y in zip(direct["items"],reverse["items"][::-1]):
            require(np.allclose(x["params"],y["params"],atol=1.e-7,rtol=1.e-8),"order dependence")
        checks.append(dict(pairs=[p[1] for p in pair],relative_error=rel.tolist(),
                           unlinked=False,duplicates=False,redundant=False,reverse=True))
    require(len(checks)==2,"not checked")
    result=dict(train_only=True,pairs=checks,module=sha(ROOT/"software/host_pc/geometry_v10/multiview.py"),
                verifier=sha(Path(__file__)),sequence=sha(SIM/(parent+".json")))
    print("PASS 22 joint derivatives and symmetry",store(OUT/("check_pair_"+result["module"][:12]+".json"),result,True))

if __name__=="__main__":check(sys.argv[1])
