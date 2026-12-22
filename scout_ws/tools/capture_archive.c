// Capture only the sibling Scout archive RViz client, never the desktop.
// cc -O2 tools/capture_archive.c -o build/capture_archive -lX11 -l:libXcomposite.so.1 -lpng
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/Xatom.h>
#include <png.h>

extern void XCompositeRedirectWindow(Display *, Window, int);
extern Pixmap XCompositeNameWindowPixmap(Display *, Window);

static unsigned long sibling(Display *d, Window w) {
    Atom type;
    int format;
    unsigned long n, left;
    unsigned char *data = NULL;
    if (XGetWindowProperty(d, w, XInternAtom(d, "_NET_WM_PID", True), 0, 1, False,
                           XA_CARDINAL, &type, &format, &n, &left, &data) != Success ||
        type != XA_CARDINAL || format != 32 || n != 1 || left || !data) return 0;
    unsigned long pid = *(unsigned long *)data;
    XFree(data);
    char path[80], name[32], state;
    long owner = -1;
    snprintf(path, sizeof(path), "/proc/%lu/stat", pid);
    FILE *stat = fopen(path, "r");
    if (!stat) return 0;
    int fields = fscanf(stat, "%*d (%31[^)]) %c %ld", name, &state, &owner);
    fclose(stat);
    if (fields != 3 || strcmp(name, "rviz2") || state == 'Z' || owner != getppid()) return 0;
    return pid;
}

int main(int argc, char **argv) {
    if (argc != 3) return 1;
    Display *d = XOpenDisplay(NULL);
    Window w = strtoul(argv[1], NULL, 0);
    XTextProperty title;
    XClassHint hint;
    if (!d || !w || !XGetClassHint(d, w, &hint) || !hint.res_name || strcmp(hint.res_name, "rviz2") ||
        !XGetTextProperty(d, w, &title, XInternAtom(d, "_NET_WM_NAME", False)) ||
        !title.value || !strstr((char *)title.value, "scout_bringup/rviz/scout.rviz")) return 2;
    unsigned long pid = sibling(d, w);
    if (!pid) return 3;
    XCompositeRedirectWindow(d, w, 0);
    XSync(d, 0);
    Pixmap pix = XCompositeNameWindowPixmap(d, w);
    Window root;
    int x, y;
    unsigned width, height, border, depth;
    if (!XGetGeometry(d, pix, &root, &x, &y, &width, &height, &border, &depth) ||
        width < 400 || width > 4096 || height < 300 || height > 4096) return 4;
    XImage *img = XGetImage(d, pix, 0, 0, width, height, AllPlanes, ZPixmap);
    if (!img || img->bits_per_pixel != 32) return 5;
    png_image info = {0};
    info.version = PNG_IMAGE_VERSION;
    info.width = width;
    info.height = height;
    info.format = PNG_FORMAT_BGRA;
    for (unsigned yy=0; yy<height; yy++)
        for (unsigned xx=0; xx<width; xx++)
            img->data[yy*img->bytes_per_line + xx*4 + 3] = (char)255;
    FILE *out = fopen(argv[2], "wbx");
    if (!out || !png_image_write_to_stdio(&info, out, 0, img->data, img->bytes_per_line, NULL)
        || fclose(out)) return 6;
    printf("Captured RViz pid=%lu window=0x%lx size=%ux%u\n", pid, w, width, height);
    XDestroyImage(img);
    XFreePixmap(d, pix);
    XCloseDisplay(d);
    return 0;
}
