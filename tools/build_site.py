from pathlib import Path
import html,re,json
p=Path(__file__).resolve().parents[1]
docs=[p/'README.md']+sorted((p/'docs').glob('0*.md'))+[p/'docs/api-reference.md',p/'docs/report.md',p/'docs/validation.md']+sorted((p/'docs/history').glob('*.md'))
slugs={f.resolve():'overview' if f.name=='README.md' else re.sub('[^a-z0-9-]','-',f.stem.lower()) for f in docs}

def href(target,src):
 if target.startswith(('http:','https:','#','mailto:')):return target
 base,sep,fragment=target.partition('#');f=(src.parent/base).resolve()
 if f in slugs:return '#'+slugs[f]
 try:rel=f.relative_to(p.resolve()).as_posix()
 except ValueError:rel=target
 return rel+('#'+fragment if sep else '')
def inline(text,src):
 # Escape literal prose first; formatting comes only from known Markdown syntax.
 tokens={}
 def token(value):
  key='ZZTOKEN'+str(len(tokens))+'ZZ';tokens[key]=value;return key
 text=re.sub(r'`([^`]+)`',lambda m:token('<code>'+html.escape(m[1])+'</code>'),text)
 text=re.sub(r'!\[([^\]]*)\]\(([^)]+)\)',lambda m:token('<figure><img loading="lazy" src="'+html.escape(href(m[2],src),quote=True)+'" alt="'+html.escape(m[1],quote=True)+'"><figcaption>'+html.escape(m[1])+'</figcaption></figure>'),text)
 text=re.sub(r'\[([^\]]+)\]\(([^)]+)\)',lambda m:token('<a href="'+html.escape(href(m[2],src),quote=True)+'">'+html.escape(m[1])+'</a>'),text)
 text=html.escape(text)
 text=re.sub(r'\*\*(.+?)\*\*',r'<strong>\1</strong>',text)
 for k,v in tokens.items():text=text.replace(k,v)
 return text

def render(src):
 lines=src.read_text().splitlines();out=[];i=0
 while i<len(lines):
  line=lines[i].strip()
  if not line:i+=1;continue
  if line.startswith('```'):
   lang=line[3:];i+=1;buf=[]
   while i<len(lines) and not lines[i].startswith('```'):buf.append(lines[i]);i+=1
   if lang=='mermaid':out.append('<p class="note">영상 검출 → 원판 XY → 궤적 추정 → 시각·자세 계획 → 파지·분류·복귀 → 재관측</p>')
   else:out.append('<pre><code>'+html.escape('\n'.join(buf))+'</code></pre>')
   i+=1;continue
  if line.startswith('|'):
   rows=[]
   while i<len(lines) and lines[i].strip().startswith('|'):
    cells=[s.strip() for s in lines[i].strip().strip('|').split('|')]
    if not all(re.fullmatch(r':?-+:?',c) for c in cells):rows.append(cells)
    i+=1
   out.append('<div class="table-wrap"><table>')
   for j,row in enumerate(rows):out.append('<tr>'+''.join(('<th>' if j==0 else '<td>')+inline(c,src)+('</th>' if j==0 else '</td>') for c in row)+'</tr>')
   out.append('</table></div>');continue
  if line.startswith('#'):
   m=re.match(r'(#+)\s+(.*)',line)
   if m:level=min(6,len(m[1])+1);out.append(f'<h{level}>'+inline(m[2],src)+f'</h{level}>');i+=1;continue
  if line.startswith('> '):out.append('<aside>'+inline(line[2:],src)+'</aside>');i+=1;continue
  if re.match(r'^(?:- |\d+\. )',line):
   out.append('<ul>')
   while i<len(lines) and re.match(r'^(?:- |\d+\. )',lines[i].strip()):
    out.append('<li>'+inline(re.sub(r'^(?:- |\d+\. )','',lines[i].strip()),src)+'</li>');i+=1
   out.append('</ul>');continue
  para=[line];i+=1
  while i<len(lines) and lines[i].strip() and not re.match(r'^(?:#|\||```|> |- |\d+\. )',lines[i].strip()):para.append(lines[i].strip());i+=1
  out.append('<p>'+inline(' '.join(para),src)+'</p>')
 return '\n'.join(out)

nav=''.join('<a href="#'+slugs[f.resolve()]+'">'+html.escape('프로젝트 소개' if f.name=='README.md' else f.read_text().splitlines()[0].lstrip('# '))+'</a>' for f in docs[:8])
sections=[]
for f in docs:
 body=render(f);slug=slugs[f.resolve()]
 if f.name in ('api-reference.md','report.md') or f.parent.name=='history':body='<details><summary>'+html.escape(f.read_text().splitlines()[0].lstrip('# '))+' — 펼쳐 읽기</summary>'+body+'</details>'
 sections.append('<section id="'+slug+'" class="doc-section">'+body+'</section>')
code=[]
for f in sorted((p/'robot').glob('*.py'))+sorted((p/'simulation/matlab').glob('*.m')):
 code.append('<details><summary>'+html.escape(str(f.relative_to(p)))+'</summary><p><a download href="'+html.escape(str(f.relative_to(p)))+'">원본 코드 내려받기</a></p><pre><code>'+html.escape(f.read_text())+'</code></pre></details>')
css='''*{box-sizing:border-box}html{scroll-behavior:smooth;scroll-padding-top:30px}body{margin:0;background:#f7f7f2;color:#172f36;font:16px/1.85 system-ui,-apple-system,"Noto Sans KR",sans-serif}a{color:#08795e;text-underline-offset:4px}header{background:#102d34;color:#f8faf5;padding:65px max(6vw,24px);display:grid;grid-template-columns:1.5fr 1fr;gap:48px;align-items:center}.eyebrow{color:#7ce2bd;letter-spacing:3px;font-size:12px;font-weight:700}header h1{font-size:clamp(30px,4.1vw,58px);line-height:1.25;letter-spacing:-2px;margin:20px 0}header p{color:#b5cdcf;max-width:650px}header img{width:100%;height:380px;object-fit:contain;background:#e4e9e3;border-radius:8px}.hero-actions{display:flex;gap:12px;flex-wrap:wrap}.hero-actions a{display:inline-block;padding:10px 20px;border-radius:5px;background:#8be5bd;color:#102d34;font-weight:700;text-decoration:none}.hero-actions a+ a{background:#28454d;color:white}.stats{display:grid;grid-template-columns:repeat(4,1fr);padding:28px max(6vw,24px);background:#e8ede5;gap:28px}.stat b{font-size:30px;display:block;line-height:1.3}.stat span{font-size:13px;color:#516968}.layout{display:grid;grid-template-columns:220px minmax(0,1000px);gap:55px;max-width:1400px;padding:50px 32px;margin:auto}nav{position:sticky;top:25px;align-self:start}nav small{display:block;letter-spacing:2px;color:#67817e;margin-bottom:18px}nav a{display:block;padding:8px 0;border-bottom:1px solid #dce3dc;text-decoration:none;font-size:14px}main{min-width:0}.doc-section{border-bottom:1px solid #d4ddd5;padding:0 0 42px;margin-bottom:45px}.doc-section>h2{font-size:30px;letter-spacing:-1px}h3{font-size:23px;margin:38px 0 15px}h4{font-size:19px}p{margin:16px 0}.table-wrap{overflow-x:auto;margin:22px 0}table{border-collapse:collapse;width:100%;font-size:14px}th{background:#e7ece4;text-align:left;color:#294840}td,th{padding:12px 14px;border-bottom:1px solid #d6ded5;vertical-align:top}code{background:#e8ede5;padding:2px 5px;border-radius:3px;font-size:.87em;overflow-wrap:anywhere}pre{background:#142e35;color:#d7eee5;padding:22px;border-radius:6px;overflow:auto;font-size:13px;line-height:1.7}pre code{background:none;color:inherit;padding:0;overflow-wrap:normal}figure{margin:28px 0}figure img{max-width:100%;max-height:580px;object-fit:contain;background:white;border:1px solid #dee5dc;border-radius:4px}figcaption{font-size:12px;color:#617771;margin-top:7px}aside,.note{background:#e5f1e5;border-left:3px solid #48876c;padding:14px 20px;font-size:14px}details{margin:14px 0;background:#eef1ea;padding:16px;border-radius:5px}summary{cursor:pointer;font-weight:650;color:#1f5747}details pre{max-height:650px}footer{background:#102d34;color:#b5cdcf;padding:35px max(6vw,24px);font-size:13px}@media(max-width:850px){header{grid-template-columns:1fr;padding:35px 24px;gap:24px}header img{height:270px}.stats{grid-template-columns:repeat(2,1fr)}.layout{grid-template-columns:1fr;padding:25px 20px;gap:20px}nav{position:static;display:flex;gap:10px;overflow:auto;white-space:nowrap}nav small{display:none}nav a{flex-shrink:0}h3{font-size:21px}}'''
page='''<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><meta name="description" content="OMX-F와 Jetson으로 회전 물체의 미래 위치를 예측해 파지하고 색상별 분류하는 프로젝트. 코드, 구현 방법, 실험 결과와 실행 가이드."><title>OMX · 미래 위치 예측과 로봇 파지</title><style>'''+css+'''</style></head><body><header><div><div class="eyebrow">HANYANG UNIVERSITY · ELECTRICAL ENGINEERING</div><h1>움직이는 물체의<br>미래 위치를 향해.</h1><p>회전판을 멈추지 않고, 예상 접촉 시각의 위치를 계산해 파지합니다. 영상 인식부터 로봇 제어, 색상별 분류까지 연결한 졸업작품의 구현 기록입니다.</p><div class="hero-actions"><a href="#01-system">시스템 살펴보기 ↗</a><a href="#source-code">코드 읽기</a></div></div><figure><img src="docs/assets/image1.png" alt="실제 OMX-F 로봇팔, 카메라, 회전판과 색상 분류 통"></figure></header><div class="stats"><div class="stat"><b>350</b><span>시뮬레이션 세션</span></div><div class="stat"><b>1,400</b><span>방법별 예측 결과</span></div><div class="stat"><b>2.161 mm</b><span>일정 속도 / 칼만필터 RMSE</span></div><div class="stat"><b>3 colors</b><span>회전 중 파지·분류·복귀</span></div></div><div class="layout"><nav><small>PROJECT NOTEBOOK</small>'''+nav+'''<a href="#source-code">전체 소스코드</a><a href="#report">보고서 전문</a></nav><main>'''+''.join(sections)+'''<section id="source-code" class="doc-section"><h2>전체 소스코드</h2><p>최종 실물 Python 16개와 MATLAB 9개 파일을 펼쳐 읽거나 내려받을 수 있습니다. 기록의 원본 구조를 유지했습니다.</p>'''+''.join(code)+'''</section></main></div><footer>미래 위치 예측 기반 회전 물체 파지 및 색상별 자동 분류 · 신채은 / 김채영<br>시뮬레이션 오차와 실물 동작 확인은 서로 다른 평가입니다. 원본 코드·CSV·로그에 근거해 정리했습니다.</footer></body></html>'''
(p/'index.html').write_text(page)
print('Built static project page:',len(page.encode()),'bytes')
