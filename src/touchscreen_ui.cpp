#include "touchscreen_ui.h"
#include "touchscreen_font.h"
#include <algorithm>
#include <cstdio>

namespace touchscreen_ui {
namespace {

// 将 8 位 RGB 转换成屏幕缓冲区的 RGB565，三种颜色分别占 5、6、5 位。
constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b) {
  return uint16_t((uint16_t(r & 0xf8) << 8) | (uint16_t(g & 0xfc) << 3) | (b >> 3));
}
constexpr uint16_t kBg=rgb(10,18,30),kPanel=rgb(23,37,53),kBorder=rgb(42,65,82);
constexpr uint16_t kText=rgb(234,242,249),kMuted=rgb(146,168,188),kAccent=rgb(53,221,188);
constexpr uint16_t kWarn=rgb(255,192,95),kWhite=0xffff,kBlack=0;

// 绘制实心矩形前先裁剪到屏幕边界，防止写出帧缓冲区。
void rect(uint16_t*p,int x,int y,int w,int h,uint16_t c){
  int rx=x+w;if(rx>kWidth)rx=kWidth;int by=y+h;if(by>kHeight)by=kHeight;
  if(x<0)x=0;if(y<0)y=0;if(x>=rx||y>=by)return;
  for(int r=y;r<by;++r)std::fill(p+r*kWidth+x,p+r*kWidth+rx,c);
}
// 用相交的矩形填满主体，再以圆形像素补齐四个圆角。
void rrect(uint16_t*p,int x,int y,int w,int h,int r,uint16_t c){
  rect(p,x+r,y,w-2*r,h,c);rect(p,x,y+r,w,h-2*r,c);
  for(int dy=-r;dy<=r;++dy)for(int dx=-r;dx<=r;++dx)if(dx*dx+dy*dy<=r*r)rect(p,x+r+dx,y+r+dy,1,1,c);
  for(int dy=-r;dy<=r;++dy)for(int dx=-r;dx<=r;++dx)if(dx*dx+dy*dy<=r*r)rect(p,x+w-r-1+dx,y+r+dy,1,1,c);
  for(int dy=-r;dy<=r;++dy)for(int dx=-r;dx<=r;++dx)if(dx*dx+dy*dy<=r*r)rect(p,x+r+dx,y+h-r-1+dy,1,1,c);
  for(int dy=-r;dy<=r;++dy)for(int dx=-r;dx<=r;++dx)if(dx*dx+dy*dy<=r*r)rect(p,x+w-r-1+dx,y+h-r-1+dy,1,1,c);
}

// 先从 UTF-8 文本读出 Unicode 码点，再在有序字形表中二分查找。缺字回退为问号。

const touchscreen_font::Glyph *gFind(uint32_t cp) {
  size_t lo=0, n=sizeof(touchscreen_font::glyphs)/sizeof(touchscreen_font::glyphs[0]), hi=n;
  while(lo<hi){size_t m=lo+(hi-lo)/2; if(touchscreen_font::glyphs[m].codepoint<cp)lo=m+1;else hi=m;}
  if(lo<n && touchscreen_font::glyphs[lo].codepoint==cp) return &touchscreen_font::glyphs[lo];
  return cp=='?' ? nullptr : gFind('?');
}

// 每次解码一个字符并推进读指针，非法或截断的字节序列按问号处理。
uint32_t utf8next(const char*t,size_t lim,size_t&i){
  uint8_t f=t[i++]; if(f<0x80)return f;
  unsigned n; uint32_t cp;
  if(f>=0xc2&&f<=0xdf){n=1;cp=f&0x1f;}else if(f>=0xe0&&f<=0xef){n=2;cp=f&0x0f;}
  else if(f>=0xf0&&f<=0xf4){n=3;cp=f&0x07;}else return'?';
  if(i+n>lim)return'?';
  for(unsigned k=0;k<n;++k){uint8_t b=t[i+k];if((b&0xc0)!=0x80)return'?';cp=(cp<<6)|(b&0x3f);}
  i+=n;
  return(n==1&&cp<0x80||n==2&&cp<0x800||n==3&&cp<0x10000||cp>0x10ffff||(cp>=0xd800&&cp<=0xdfff))?'?':cp;
}

// 字库使用单色位图。只画置位的像素，其余位置保留原背景。
void gDraw(uint16_t*p,const touchscreen_font::Glyph&g,int x,int y,uint16_t c,int cr){
  unsigned s=(g.width+7)/8;
  for(unsigned r=0;r<touchscreen_font::kHeight;++r){
    if(y+int(r)<0||y+int(r)>=kHeight)continue;
    for(unsigned col=0;col<g.width;++col){
      int tx=x+g.left+int(col);if(tx<0||tx>=cr||tx>=kWidth)continue;
      if(touchscreen_font::bitmap[g.offset+r*s+col/8]&(0x80>>(col&7)))
        p[(y+r)*kWidth+tx]=c;
    }
  }
}

int gWidth(const char*v,size_t lim){int w=0;for(size_t i=0;i<lim&&v[i];){auto*g=gFind(utf8next(v,lim,i));if(g)w+=g->advance;}return w;}

// 先计算文字宽度，超出区域时给末尾三个点留出空间。
void gText(uint16_t*p,int x,int y,const char*v,size_t lim,uint16_t c,int mw){
  if(!v||mw<=0)return;
  bool sh=gWidth(v,lim)>mw; int rt=x+mw, dw=gFind('.')?gFind('.')->advance:4, av=sh?mw-3*dw:mw, cur=x;
  for(size_t i=0;i<lim&&v[i];){auto*g=gFind(utf8next(v,lim,i));if(!g)continue;if(cur+g->advance>x+av)break;gDraw(p,*g,cur,y,c,rt);cur+=g->advance;}
  if(sh)for(int i=0;i<3;++i){gDraw(p,*gFind('.'),cur,y,c,rt);cur+=dw;}
}

void gCenter(uint16_t*p,int x,int y,int w,const char*v,uint16_t c){
  if(!v)return; int w2=gWidth(v,128); gText(p,x+(w-w2)/2,y,v,128,c,w);
}

bool inside(uint16_t x,uint16_t y,int l,int t,int w,int h){return int(x)>=l&&int(x)<l+w&&int(y)>=t&&int(y)<t+h;}
}

// 将界面绘制到内存。由屏幕任务决定刷整屏、状态栏和底栏，或单独刷相机预览。
void render(const State&s,uint16_t*fb){
  if(!fb)return;
  rect(fb,0,0,kWidth,kHeight,kBg);

  // 顶栏高度 28 像素，依次显示当前 Wi-Fi 名称、时钟和 Wi-Fi 状态。
  rrect(fb,0,0,240,28,0,kPanel);
  // 已与轮足主板建立通信时，左侧 Wi-Fi 名称用强调色显示。
  gText(fb,20,4,s.ssid[0]?s.ssid:"---",31,s.robotConnected?kAccent:kWhite,100);
  // 时钟居中，未获得时间时显示占位符。
  gCenter(fb,0,4,240,s.timeStr[0]?s.timeStr:"--:--:--",kText);
  // 顶栏右侧只反映 Wi-Fi 连接状态。
  gText(fb,184,4,s.wifiConnected?"WiFi":"WiFi OFF",8,s.wifiConnected?kAccent:kText,56);

  // 预览区由屏幕任务填入相机帧。摄像头关闭或近期没有有效帧时，在黑底上显示状态。
  rect(fb,kPreviewX,kPreviewY,kPreviewWidth,kPreviewHeight,kBlack);
  const int messageY = kPreviewY + (kPreviewHeight - touchscreen_font::kHeight) / 2;
  if(!s.cameraEnabled){
    gCenter(fb,0,messageY,kWidth,"摄像头已关闭",kWarn);
  }else if(!s.cameraReady){
    gCenter(fb,0,messageY,kWidth,"摄像头未就绪",kWarn);
  }

  // 预览区下方显示本机 IP。Wi-Fi 未连接时显示占位符。
  char ipBuf[64];
  snprintf(ipBuf,64,"IP %s",s.wifiConnected&&s.ip[0]?s.ip:"---");
  gText(fb,8,kPreviewY+kPreviewHeight+4,ipBuf,63,kMuted,224);

  // 底部白光按钮用颜色和文案呈现当前开关状态。
  rrect(fb,10,244,220,36,10,s.lightOn?kAccent:kBorder);
  gCenter(fb,10,250,220,s.lightOn?"关闭白光":"开启白光",s.lightOn?kBlack:kText);
}

// 点击区与白光按钮的外接矩形一致。屏幕任务根据有效的释放和按下事件触发操作。
Action hitTest(uint16_t x,uint16_t y){
  if(x>=kWidth||y>=kHeight)return Action::None;
  if(inside(x,y,10,244,220,36))return Action::ToggleLight;
  return Action::None;
}
}
