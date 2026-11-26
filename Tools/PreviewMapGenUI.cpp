// Resource-only UI verification: the editor extension is never executed.
#include <windows.h>
#include <commctrl.h>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {
    std::filesystem::path root;
    std::vector<HFONT> fonts;
    std::ofstream metrics;
    int failures=0;
    const int sliders[6]={7030,7031,7037,7038,7043,7046},values[6]={7035,7036,7041,7042,7045,7048};
    std::wstring Wide(const std::string& value) {
        const int size=MultiByteToWideChar(CP_UTF8,0,value.data(),static_cast<int>(value.size()),nullptr,0);
        std::wstring out(size,L' ');MultiByteToWideChar(CP_UTF8,0,value.data(),static_cast<int>(value.size()),&out[0],size);return out;
    }
    std::map<std::string,std::wstring> Language(bool chinese) {
        std::ifstream in(root/L"Supplementary"/(chinese?L"FALanguage_Chinese.ini":L"FALanguage_English.ini"));
        std::map<std::string,std::wstring> out;std::string line;
        while(std::getline(in,line)){if(!line.empty() && line.back()=='\r')line.pop_back();const auto at=line.find('=');if(at!=std::string::npos)out[line.substr(0,at)]=Wide(line.substr(at+1));}
        return out;
    }
    INT_PTR CALLBACK Page(HWND page,UINT message,WPARAM,LPARAM data) {
        if(message==WM_HSCROLL)for(int i=0;i<6;++i)if(reinterpret_cast<HWND>(data)==GetDlgItem(page,sliders[i]))
            SetDlgItemInt(page,values[i],static_cast<UINT>(SendDlgItemMessage(page,sliders[i],TBM_GETPOS,0,0)),FALSE);
        return FALSE;
    }
    LRESULT CALLBACK Window(HWND window,UINT message,WPARAM w,LPARAM l) {
        if(message==WM_DESTROY){PostQuitMessage(0);return 0;}return DefWindowProc(window,message,w,l);
    }
}

int WINAPI wWinMain(HINSTANCE instance,HINSTANCE,PWSTR,int)
{
    SetThreadDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
    wchar_t exe[MAX_PATH]={};GetModuleFileName(nullptr,exe,MAX_PATH);
    root=std::filesystem::path(exe).parent_path().parent_path().parent_path().parent_path();
    metrics.open(root/L"MapGenerator/Release/SlopeContourQA/ui-layout.tsv");
    metrics<<"language\tdpi\tcontrol\ttext_width\tavailable_width\tstatus\n";
    const auto dll=root/L"Release/RMGSlopeContourVerified/FA2sp.dll";
    HMODULE module=LoadLibraryEx(dll.c_str(),nullptr,LOAD_LIBRARY_AS_DATAFILE|LOAD_LIBRARY_AS_IMAGE_RESOURCE);
    if(!module)return 2;
    INITCOMMONCONTROLSEX controls{sizeof(controls),ICC_BAR_CLASSES|ICC_STANDARD_CLASSES};InitCommonControlsEx(&controls);
    WNDCLASS wc{};wc.hInstance=instance;wc.lpszClassName=L"RMGResourcePreview";wc.lpfnWndProc=Window;
    wc.hCursor=LoadCursor(nullptr,IDC_ARROW);wc.hbrBackground=reinterpret_cast<HBRUSH>(COLOR_BTNFACE+1);RegisterClass(&wc);
    HWND parent=CreateWindow(wc.lpszClassName,L"RMG compiled dialog 350 | Chinese / English | 100%, 125%, 150%",WS_OVERLAPPEDWINDOW,
        15,15,1870,1020,nullptr,nullptr,instance,nullptr);
    const std::pair<int,const char*> labels[]={
        {7020,"MgLandType"},{7024,"MgSeed"},{7029,"MgRandomSeed"},{7008,"MgWholeMap"},
        {7033,"MgOreDensity"},{7034,"MgVegetation"},{7039,"MgWater"},{7040,"MgCliffDensity"},
        {7044,"MgConnectivity"},{7047,"MgSlopeDensity"},{7017,"MgWithTech"},{7019,"MgDescription"}};
    const int dpiValues[3]={96,120,144};int x=8;
    for(int column=0;column<3;++column) {
        int columnWidth=0;
        for(int language=0;language<2;++language) {
            const bool chinese=language==0;const auto strings=Language(chinese);const int dpi=dpiValues[column];
            HWND page=CreateDialogParam(module,MAKEINTRESOURCE(350),parent,Page,0);if(!page)return 3;
            const int originalDpi=GetDpiForWindow(page);RECT bounds{};GetWindowRect(page,&bounds);
            const int width=MulDiv(bounds.right-bounds.left,dpi,originalDpi),height=MulDiv(bounds.bottom-bounds.top,dpi,originalDpi);
            LOGFONT lf{};GetObject(reinterpret_cast<HFONT>(SendMessage(page,WM_GETFONT,0,0)),sizeof(lf),&lf);
            lf.lfHeight=MulDiv(lf.lfHeight,dpi,originalDpi);HFONT font=CreateFontIndirect(&lf);fonts.push_back(font);
            for(HWND child=GetWindow(page,GW_CHILD);child;child=GetWindow(child,GW_HWNDNEXT)) {
                RECT r{};GetWindowRect(child,&r);MapWindowPoints(HWND_DESKTOP,page,reinterpret_cast<POINT*>(&r),2);
                SetWindowPos(child,nullptr,MulDiv(r.left,dpi,originalDpi),MulDiv(r.top,dpi,originalDpi),MulDiv(r.right-r.left,dpi,originalDpi),MulDiv(r.bottom-r.top,dpi,originalDpi),SWP_NOZORDER);
                SendMessage(child,WM_SETFONT,reinterpret_cast<WPARAM>(font),TRUE);
            }
            SendMessage(page,WM_SETFONT,reinterpret_cast<WPARAM>(font),TRUE);
            for(const auto label:labels){const auto found=strings.find(std::string("CTerrainGenerator.")+label.second);if(found!=strings.end())SetDlgItemText(page,label.first,found->second.c_str());}
            SetDlgItemText(page,7004,L"38347937");SendDlgItemMessage(page,7000,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(chinese?L"内陆":L"Inland"));SendDlgItemMessage(page,7000,CB_SETCURSEL,0,0);
            for(int i=0;i<6;++i){SendDlgItemMessage(page,sliders[i],TBM_SETRANGE,TRUE,MAKELPARAM(0,100));SendDlgItemMessage(page,sliders[i],TBM_SETPOS,TRUE,i==4?100:50);SetDlgItemInt(page,values[i],i==4?100:50,FALSE);}
            for(const auto label:labels) {
                if(label.first==7019)continue;HWND child=GetDlgItem(page,label.first);wchar_t text[512]={};GetWindowText(child,text,512);
                HDC dc=GetDC(child);auto prior=SelectObject(dc,font);SIZE size{};GetTextExtentPoint32(dc,text,lstrlen(text),&size);SelectObject(dc,prior);ReleaseDC(child,dc);
                RECT rect{};GetClientRect(child,&rect);const bool fits=size.cx<=rect.right;
                metrics<<(chinese?"Chinese":"English")<<'\t'<<dpi<<'\t'<<label.first<<'\t'<<size.cx<<'\t'<<rect.right<<'\t'<<(fits?"PASS":"CLIPPED")<<'\n';failures+=!fits;
            }
            const int y=32+language*430;
            std::wstring title=(chinese?L"Chinese":L"English")+std::wstring(L" / ")+std::to_wstring(dpi*100/96)+L"%";
            CreateWindow(L"STATIC",title.c_str(),WS_CHILD|WS_VISIBLE,x,y-24,width,22,parent,nullptr,instance,nullptr);
            SetWindowPos(page,nullptr,x,y,width,height,SWP_NOZORDER|SWP_SHOWWINDOW);columnWidth=width;
        }
        x+=columnWidth+12;
    }
    metrics<<"failures\t"<<failures<<'\n';metrics.flush();
    ShowWindow(parent,SW_SHOW);UpdateWindow(parent);MSG message;
    while(GetMessage(&message,nullptr,0,0)>0){if(!IsDialogMessage(parent,&message)){TranslateMessage(&message);DispatchMessage(&message);}}
    for(auto font:fonts)DeleteObject(font);FreeLibrary(module);return failures?1:0;
}
