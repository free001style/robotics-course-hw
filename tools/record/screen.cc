// Read an X11 virtual screen and stream planar I420 to a video encoder.
// The remote lab has Xlib runtime libraries without X11 development headers.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <vector>
extern "C" {
struct Display;
struct XImage {
  int width, height, xoffset, format;
  char *data;
  int byte_order, bitmap_unit, bitmap_bit_order, bitmap_pad, depth, bytes_per_line, bits_per_pixel;
  unsigned long red_mask, green_mask, blue_mask;
};
Display *XOpenDisplay(const char*);
unsigned long XDefaultRootWindow(Display*);
XImage *XGetImage(Display*, unsigned long, int, int, unsigned, unsigned, unsigned long, int);
int XDestroyImage(XImage*);
int XCloseDisplay(Display*);
}
int main(int argc, char **argv) {
  constexpr int W=1600, H=760, FPS=15;
  Display *d=XOpenDisplay(nullptr);
  if (!d) return 1;
  auto root=XDefaultRootWindow(d);
  int frames=(argc>1 ? std::atoi(argv[1]) : 16)*FPS;
  std::vector<unsigned char> buf(W*H*3/2);
  const auto start=std::chrono::steady_clock::now();
  for (int n=0;n<frames;++n) {
    std::this_thread::sleep_until(start+std::chrono::microseconds(1000000LL*n/FPS));
    auto img=XGetImage(d,root,0,0,W,H,~0UL,2);
    if (!img || img->bits_per_pixel!=32 || img->red_mask!=0xff0000) return 2;
    for (int y=0;y<H;y+=2) for (int x=0;x<W;x+=2) {
      int sr=0,sg=0,sb=0;
      for (int j=0;j<2;++j) for (int i=0;i<2;++i) {
        const auto p=reinterpret_cast<unsigned char*>(img->data)+(y+j)*img->bytes_per_line+(x+i)*4;
        int b=p[0],g=p[1],r=p[2];
        sr+=r; sg+=g; sb+=b;
        buf[(y+j)*W+x+i]=16+((66*r+129*g+25*b+128)>>8);
      }
      int k=y/2*(W/2)+x/2;
      buf[W*H+k]=128+((-38*sr-74*sg+112*sb+512)>>10);
      buf[W*H*5/4+k]=128+((112*sr-94*sg-18*sb+512)>>10);
    }
    XDestroyImage(img);
    if (std::fwrite(buf.data(),1,buf.size(),stdout)!=buf.size()) return 3;
  }
  XCloseDisplay(d);
  return 0;
}
