"""Optional recording tool. Runtime and assessment use only the standard library."""
import argparse
import json
import subprocess
from pathlib import Path


def main():
    from playwright.sync_api import sync_playwright
    parser=argparse.ArgumentParser()
    parser.add_argument('replay',type=Path)
    parser.add_argument('out',type=Path)
    parser.add_argument('--channel',default='msedge')
    parser.add_argument('--video', action='store_true', help='also write advanced_navigation.mp4')
    parser.add_argument('--film-speed',type=float,default=1.)
    if not 0 < (args:=parser.parse_args()).film_speed <= 10:
        parser.error('film speed must be in (0,10]')
    args.out.mkdir(parents=True,exist_ok=True)
    with sync_playwright() as engine:
        browser=engine.chromium.launch(channel=args.channel, headless=True)
        page=browser.new_page(viewport={'width':1120,'height':760},device_scale_factor=1)
        errors=[]
        page.on('pageerror',lambda e: errors.append(str(e)))
        page.goto(args.replay.resolve().as_uri())
        page.locator('#jumps button').first.wait_for()
        for name,label in [('pick','首次抓取'),('detour','异常处置'),('place','首次放置'),('finished','任务结束')]:
            page.get_by_role('button',name=label,exact=True).click()
            page.screenshot(path=str(args.out/(name+'.png')),full_page=True)
        assert '3 件' in page.locator('#load').inner_text()
        page.locator('#play').click()
        page.wait_for_function("Number(document.getElementById('seek').value)>0")
        page.locator('#play').click()
        assert page.locator('#play').inner_text()=='播放'
        if page.evaluate('Boolean(window.replay)'):
            page.evaluate('''() => {
                const {frames,times,setTime}=window.replay;
                const diagonal=frames.findIndex((f,i)=>
                    i && f.label==='move' && f.pos[0]!==frames[i-1].pos[0] && f.pos[1]!==frames[i-1].pos[1]);
                if(diagonal>0 && !frames[diagonal].motion?.length) {
                    const sample=setTime((times[diagonal]+times[diagonal-1])/2);
                    const before=frames[diagonal-1].pos, after=frames[diagonal].pos;
                    if(Math.abs(sample[0]-(before[0]+after[0])/2)>1e-8 ||
                       Math.abs(sample[1]-(before[1]+after[1])/2)>1e-8)
                        throw Error('motion interpolation left the segment');
                }
                const curved=frames.findIndex(frame=>frame.motion?.some(piece=>piece.kind==='arc'));
                if(curved>0) {
                    const middle=setTime((times[curved]+times[curved-1])/2);
                    if(middle.some(value=>!Number.isFinite(value))) throw Error('curve replay did not render');
                }
                const held=frames.findIndex(f=>f.label==='sensor_missing');
                if(held>=0 && held<frames.length-1 && frames[held+1].label!=='move'){
                    const sample=setTime((times[held]+times[held+1])/2);
                    if(sample.some((v,i)=>v!==(frames[held].pose||frames[held].pos)[i])) throw Error('waiting pose moved');
                }
            }''')
        assert not errors,errors
        if args.video:
            capture_video(browser,args.replay,args.out,args.film_speed)
        print(json.dumps({'browser':browser.version,'screenshots':4,'playback':'passed'}))
        browser.close()


def capture_video(browser,replay,out,speed=1.):
    from imageio_ffmpeg import get_ffmpeg_exe

    page=browser.new_page(viewport={'width':1160,'height':800})
    page.goto(replay.resolve().as_uri())
    duration=page.evaluate('window.replay.endTime')
    fps=18
    path=out/'advanced_navigation.mp4'
    command=[get_ffmpeg_exe(),'-hide_banner','-loglevel','error','-y','-f','image2pipe',
             '-framerate',str(fps),'-c:v','mjpeg','-i','-','-c:v','libx264','-crf','20',
             '-pix_fmt','yuv420p','-movflags','+faststart',str(path)]
    with subprocess.Popen(command,stdin=subprocess.PIPE) as encoder:
        try:
            for index in range(int((duration/speed+1800)*fps/1000)+1):
                page.evaluate('t => window.replay.setTime(t)',index*1000/fps*speed)
                encoder.stdin.write(page.screenshot(type='jpeg',quality=90))
        finally:
            encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError('failed to encode demonstration')
    page.close()


if __name__=='__main__':
    main()

