from lab_wire import sys,os,json,read,path,verify
from lab_guard import verify_guarded
if __name__=="__main__":
    run=sys.argv[2]
    guarded="receipt" in json.loads(read(path(run)/"inputs.json"))
    dst=bytes.fromhex(os.environ["PG200_LOCAL_MAC"].replace("-",""))
    print((verify_guarded if guarded else verify)(run,dst,sys.argv[1]).name,"verified")
