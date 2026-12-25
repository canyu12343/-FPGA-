"""One local launcher. Starts missing viewers for this session only, no camera controls."""
from local_gallery_v10 import DATA,Local,ThreadingHTTPServer,ROOT
from pathlib import Path
import threading,sys,os,hashlib,http.client,webbrowser
from contextlib import ExitStack

def existing(port,expected):
    c=http.client.HTTPConnection("127.0.0.1",port,timeout=3)
    try:
        try:c.request("GET","/")
        except ConnectionRefusedError:return False
        r=c.getresponse()
        if (r.status!=200 or r.getheader("X-Frame-Options")!="DENY" or
            r.getheader("Content-Length")!=str(len(expected)) or r.read(len(expected)+1)!=expected):
            raise RuntimeError(f"端口 {port} 上的内容不符合本机版本。")
        return True
    finally:c.close()

def run(args):
    if not set(args)<={"--check","--offline","--box","--serve-pair"}:raise SystemExit("use --check, --box or --offline")
    serve="--serve-pair" in args
    box="--box" in args or serve
    if box and "--offline" in args:raise SystemExit("Live geometry requires the active hardware profile.")
    check="--check" in args
    offline="--offline" in args
    pages=[]
    if not offline:
        for name in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):
            os.environ[name]="1"
        from live_portal_v10 import Viewer,Server,Portal,PORT,HOME,validate,cv2
        cv2.setNumThreads(1)
        validate()
        pages.append((PORT,Server,Viewer,HOME))
        import box_station_v10 as viewer
        pages.append((viewer.PORT,viewer.Station,viewer.Handler,viewer.HOME))
    if not box:
        if (DATA/"index.html").is_file():pages.append((18610,ThreadingHTTPServer,Local,DATA/"index.html"))
        elif offline:raise FileNotFoundError("本机缺少离线重建示例。")
        else:print("未找到本机开发集，仅可使用实板页。")
    with ExitStack() as ctx:
        launched=[]
        feed=None
        for port,server,handler,page in pages:
            if page.resolve()!=page:raise ValueError("unexpected page path")
            body=page.read_text(encoding="utf-8").encode("utf-8")
            if existing(port,body):
                if port==18612:
                    import json
                    c=http.client.HTTPConnection("127.0.0.1",port,timeout=2.)
                    try:
                        c.request("GET","/health")
                        response=c.getresponse()
                        meta=json.loads(response.read(8192))
                        if response.status!=200 or meta.get("protocol")!=3 or meta.get("metric") is not False:
                            raise RuntimeError("纸箱服务版本不同，请先退出旧版。")
                    finally:c.close()
                print(port,"已打开");continue
            if check:
                print(port,"未启动");continue
            opt={"feed":feed} if port==18612 else {}
            service=ctx.enter_context(server(("127.0.0.1",port),handler,**opt))
            if port==18611:
                feed=service.feed=Portal()
                threading.Thread(target=service.feed.stream,daemon=True).start()
            threading.Thread(target=service.serve_forever,daemon=True).start()
            ctx.callback(service.shutdown)
            if not existing(port,body):raise RuntimeError("启动失败")
            print(port,"本次启动")
            launched.append(port)
        if check:
            print("PASS 本地页面与配置检查。未占用摄像头端口。");return
        url="http://127.0.0.1:18610/f_08/view.html" if offline else "http://127.0.0.1:18611/"
        if box:url="http://127.0.0.1:18612/"
        print(url)
        if not serve:webbrowser.open(url,new=2)
        if launched:
            print("本机网页已开启。请保留此窗口，按 Ctrl+C 退出本次启动的服务。")
            try:threading.Event().wait()
            except KeyboardInterrupt:print("正在关闭。")
if __name__=="__main__":run(sys.argv[1:])
