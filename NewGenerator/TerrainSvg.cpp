#include "TerrainSvg.h"
#include "TerrainRules/ScenarioRules.h"
#include "TerrainRules/CliffRules.h"

#define NOMINMAX
#include <windows.h>
#include <shlwapi.h>
#include <xmllite.h>
#include <wrl/client.h>
#include <charconv>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

#pragma comment(lib,"xmllite.lib")
#pragma comment(lib,"shlwapi.lib")

namespace NewGenerator {
namespace {
using Microsoft::WRL::ComPtr;
using Rows=std::vector<RegionSpan>;
constexpr auto& palette=TerrainPreviewPalette;
constexpr std::array<std::string_view,5> waterColors{
    palette[0],"#2887ae","#38a4bc","#52bece","#79dada"
};
[[noreturn]] void Fail(const std::string& message) { throw std::runtime_error("SVG: "+message); }

std::string Ascii(const wchar_t* data) {
    std::string result;
    for (;*data;++data) result+=*data<128 ? char(*data) : *data==L'×' ? 'x' : '?';
    return result;
}

struct Numbers {
    std::string_view rest;
    void Skip() {
        const auto i=rest.find_first_not_of(" \r\n\t,");
        rest.remove_prefix(std::min(i,rest.size()));
    }
    bool Take(char c) {
        Skip();
        if (!rest.starts_with(c)) return false;
        rest.remove_prefix(1);
        return true;
    }
    void Need(char c) {
        if (!Take(c)) Fail(std::string("expected '")+c+"' in path or transform");
    }
    bool End() { Skip(); return rest.empty(); }
    double Read() {
        Skip();
        double x=0;
        const auto [end,ec]=std::from_chars(rest.data(),rest.data()+rest.size(),x);
        if (ec!=std::errc{} || !std::isfinite(x) || std::abs(x)>100000)
            Fail("invalid coordinate or unsupported path command");
        rest.remove_prefix(end-rest.data());
        return x;
    }
    int Integer() {
        const auto v=Read();
        if (int(v)!=v) Fail("expected integer");
        return int(v);
    }
};
int Integer(std::string_view value) {
    Numbers p{value};
    const int i=p.Integer();
    if (!p.End()) Fail("unexpected text after integer");
    return i;
}

SketchPoint ReadProjectedPoint(Numbers& coords,int width) {
    const auto u=coords.Read(),v=coords.Read()+.5;
    return {(u+v)*.5,(v-u)*.5+width};
}

struct Layer {
    bool wet;
    int tier;
    std::string d;
};
struct Document {
    bool preview=true;
    std::optional<GameplayLayout> gameplay;
    int width=0,height=0,players=0;
    std::vector<Layer> layers;
    std::vector<RimEdge> lips;
    std::vector<std::pair<Point,int>> waterLevels;
    std::vector<std::pair<double,double>> markers;
    std::string viewBox;
    std::vector<RampRequest> ramps;
    struct Road { bool highway; std::string points,nodes; };
    std::vector<Road> roads;
};

Document Load(const std::filesystem::path& file) {
    std::ifstream in(file,std::ios::binary|std::ios::ate);
    const auto length=in.tellg();
    if (length<=0 || length>8*1024*1024) Fail("missing, empty or larger than 8 MiB");
    std::vector<BYTE> data(static_cast<std::size_t>(length));
    if (!in.seekg(0).read(reinterpret_cast<char*>(data.data()),data.size())) Fail("read failed");
    ComPtr<IStream> stream;
    stream.Attach(SHCreateMemStream(data.data(),UINT(data.size())));
    ComPtr<IXmlReader> xml;
    if (!stream || FAILED(CreateXmlReader(__uuidof(IXmlReader),reinterpret_cast<void**>(xml.GetAddressOf()),nullptr)) ||
        FAILED(xml->SetProperty(XmlReaderProperty_DtdProcessing,DtdProcessing_Prohibit)) ||
        FAILED(xml->SetProperty(XmlReaderProperty_MaxElementDepth,32)) ||
        FAILED(xml->SetInput(stream.Get()))) Fail("cannot initialize XML reader");
    auto value=[&] {
        const wchar_t* str=nullptr;
        if (FAILED(xml->GetValue(&str,nullptr)) || !str) Fail("invalid XML value");
        return Ascii(str);
    };
    auto attr=[&](const wchar_t* name) {
        if (xml->MoveToAttributeByName(name,nullptr)!=S_OK) return std::string{};
        auto s=value();
        xml->MoveToElement();
        return s;
    };
    Document doc;
    std::string group;
    bool root=false,previewGroup=false,hasOptions=false;
    std::set<std::string> ids;
    std::array<bool,6> bands{};
    XmlNodeType type;
    HRESULT hr;
    while ((hr=xml->Read(&type))==S_OK) {
        UINT depth=0;
        xml->GetDepth(&depth);
        if (doc.preview && type==XmlNodeType_Text && depth==2) {
            const auto line=value();
            const auto split=line.find(" x ");
            if (split!=std::string::npos) {
                const auto start=line.find_last_not_of("0123456789",split-1)+1;
                doc.width=Integer(std::string_view(line).substr(start,split-start));
                doc.height=Numbers{std::string_view(line).substr(split+3)}.Integer();
            }
        }
        if (type!=XmlNodeType_Element) continue;
        const wchar_t* local=nullptr;
        if (FAILED(xml->GetLocalName(&local,nullptr))) Fail("invalid element");
        const std::wstring name(local);
        if (!depth) {
            if (name!=L"svg") Fail("expected svg root");
            root=true;
            const auto version=attr(L"data-terrain-version");
            if (!version.empty()) {
                if (version=="2") doc.gameplay.emplace();
                else if (version!="1") Fail("unknown terrain version");
                doc.preview=false;
                doc.width=Integer(attr(L"data-width"));
                doc.height=Integer(attr(L"data-height"));
                doc.players=Integer(attr(L"data-players"));
                doc.viewBox=attr(L"viewBox");
                if (!attr(L"transform").empty()) Fail("flatten transforms before import");
            }
        } else if (doc.preview) {
            if (name==L"g" && depth==1) {
                group=attr(L"transform");
                previewGroup=group.ends_with("matrix(1 1 -1 1 0 0)");
            }
            if (name==L"path" && depth==2 && previewGroup) {
                const auto fill=attr(L"fill");
                const auto found=std::ranges::find(palette,fill);
                if (found==palette.end()) continue;
                const int id=int(found-palette.begin());
                if (bands[id]) Fail("duplicate preview band");
                bands[id]=true;
                doc.layers.push_back({id==0,std::max(0,id-1),attr(L"d")});
            }
            if (name==L"circle" && depth==2 && group.starts_with("translate(")) {
                Numbers coords{std::string_view(group).substr(10)};
                const auto u=coords.Read(),v=coords.Read();
                coords.Need(')');
                doc.markers.emplace_back(u,v);
            }
            if (previewGroup && name==L"metadata" && depth==2) {
                const auto levels=attr(L"data-water-levels");
                Numbers p{levels};
                while (!p.End()) {
                    Point at{p.Integer(),p.Integer()};
                    const int level=p.Integer();
                    if (level<0 || level>4 || doc.waterLevels.size()>=4096)
                        Fail("invalid water level metadata");
                    doc.waterLevels.emplace_back(at,level);
                }
            }
            if (previewGroup && name==L"path" && attr(L"stroke")==TerrainDropColor) {
                const auto d=attr(L"d");
                Numbers p{d};
                p.Need('M');
                const Point a{p.Integer(),p.Integer()};
                p.Need('L');
                const Point b{p.Integer(),p.Integer()};
                const auto it=std::ranges::find(Direction,b-a);
                if (!p.End() || it==Direction.end()) Fail("invalid directed waterfall edge");
                RimEdge edge{{},(int(it-Direction.begin())+3)%4};
                edge.high=a-edge.Start();
                doc.lips.push_back(edge);
            }
        } else {
            if (depth!=1 || !attr(L"transform").empty()) Fail("expected flat terrain elements");
            const auto role=attr(L"data-type");
            if (name==L"metadata" && role=="options" && doc.gameplay) {
                if (hasOptions) Fail("duplicate options");
                hasOptions=true;
                auto& layout=*doc.gameplay;
                for (auto status=xml->MoveToFirstAttribute();status==S_OK;status=xml->MoveToNextAttribute()) {
                    const wchar_t* key=nullptr;
                    if (FAILED(xml->GetLocalName(&key,nullptr))) Fail("invalid option");
                    auto field=Ascii(key);
                    if (!field.starts_with("data-") || field=="data-type") continue;
                    field.erase(0,5);
                    const auto raw=value();
                    if (field=="start-fill" || field=="ore-fill" || field=="tech-fill") {
                        if (raw!="none" && raw!="auto") Fail("expected auto or none for "+field);
                        if (field=="tech-fill" && raw=="auto") layout.options.try_emplace("tech",1);
                        (field=="start-fill" ? layout.startFill : field=="ore-fill" ? layout.oreFill : layout.techFill)=raw=="auto";
                        continue;
                    }
                    static const std::set<std::string> parameters{"seed","start-area","terrain-wave","connectivity",
                        "ore","highways","roads","slopes","veg","surface-density","wetness","tech"};
                    if (!parameters.contains(field)) Fail("unknown gameplay option "+field);
                    unsigned n=0;
                    const auto [end,ec]=std::from_chars(raw.data(),raw.data()+raw.size(),n);
                    if (ec!=std::errc{} || end!=raw.data()+raw.size() ||
                        (field=="start-area" ? n<36 || n>4000 : field!="seed" && n>(field=="tech"?1u:100u)))
                        Fail("invalid option "+field);
                    layout.options[field]=n;
                }
                xml->MoveToElement();
            } else if (doc.gameplay && (role=="ore" || role=="tech" ||
                       (role=="start" && (!attr(L"data-player").empty() || !attr(L"data-placement").empty())))) {
                auto& layout=*doc.gameplay;
                GameplayObject obj;
                obj.id=attr(L"id");
                const auto& id=obj.id;
                if (id.empty() || id.size()>80 || id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-.")!=std::string::npos)
                    Fail("invalid or missing gameplay id");
                if (!ids.insert(id).second) Fail("duplicate object "+id);
                if (ids.size()>512) Fail("too many gameplay objects");
                for (auto status=xml->MoveToFirstAttribute();status==S_OK;status=xml->MoveToNextAttribute()) {
                    const wchar_t* key=nullptr;
                    if (FAILED(xml->GetLocalName(&key,nullptr))) Fail(id+" invalid attribute");
                    const auto field=Ascii(key);
                    if (!field.starts_with("data-") || field=="data-type" || field=="data-placement") continue;
                    if (role=="start" && field=="data-player") continue;
                    if (role!="start" && field=="data-for") continue;
                    if (role=="tech" && (field=="data-building" || field=="data-count")) continue;
                    if (role=="ore" && (field=="data-resource" || field=="data-cells" || field=="data-value" || field=="data-pillars")) continue;
                    Fail(id+" unsupported attribute "+field);
                }
                xml->MoveToElement();
                obj.exact=name==L"circle";
                const auto placement=attr(L"data-placement");
                if (!placement.empty() && placement!=(obj.exact?"exact":"area")) Fail(id+" unsupported placement");
                if (obj.exact) {
                    const auto pair=attr(L"cx")+" "+attr(L"cy");
                    Numbers coords{pair};
                    obj.sites.push_back(ReadProjectedPoint(coords,doc.width).Cell());
                    if (!coords.End()) Fail(id+" invalid position");
                } else if (name==L"path" && role!="start") obj.path=attr(L"d");
                else Fail(id+" unsupported geometry");
                obj.owner=attr(L"data-for");
                if (role=="start") {
                    obj.player=Integer(attr(L"data-player"));
                    if (obj.player<1 || obj.player>doc.players || !obj.owner.empty()) Fail(id+" invalid player number");
                    if (std::ranges::find(layout.starts,obj.player,&GameplayObject::player)!=layout.starts.end())
                        Fail(id+" duplicate player "+std::to_string(obj.player));
                    layout.starts.push_back(std::move(obj));
                } else if (role=="tech") {
                    obj.building=attr(L"data-building");
                    if (std::ranges::find(TechTypes,obj.building,&TechType::name)==TechTypes.end()) Fail(id+" unknown building");
                    if (const auto count=attr(L"data-count"); !count.empty()) obj.count=Integer(count);
                    if (obj.count<1 || obj.count>64 || (obj.exact && obj.count!=1)) Fail(id+" invalid building count");
                    layout.tech.push_back(std::move(obj));
                } else {
                    const auto resource=attr(L"data-resource");
                    if (resource!="gems" && resource!="ore") Fail(id+" unknown mineral");
                    obj.gems=resource=="gems";
                    if (const auto cells=attr(L"data-cells"); !cells.empty()) {
                        obj.cells=Integer(cells);
                        if (obj.cells<2 || obj.cells>65535) Fail(id+" invalid mineral cell count");
                    }
                    if (const auto rods=attr(L"data-pillars"); !rods.empty()) {
                        obj.pillars=Integer(rods);
                        if (obj.pillars<0 || obj.pillars>65535/9)
                            Fail(id+" invalid ore pillar count");
                    }
                    if (const auto amount=attr(L"data-value"); !amount.empty()) {
                        if (!obj.exact) Fail(id+" mineral value requires point placement");
                        if (obj.cells) Fail(id+" specify mineral value or cells, not both");
                        const auto [end,ec]=std::from_chars(amount.data(),amount.data()+amount.size(),obj.value);
                        if (ec!=std::errc{} || end!=amount.data()+amount.size() || obj.value<1 ||
                            obj.value>65535*MineralPrice(obj.gems)*MapGenOre::SmoothData(9))
                            Fail(id+" invalid mineral value");
                    }
                    layout.ore.push_back(std::move(obj));
                }
            } else if (name==L"path") {
                const auto kind=attr(L"data-type");
                if (kind!="water" && kind!="land") Fail("expected land or water path");
                const int tier=Integer(attr(L"data-level"));
                if (tier<0 || tier>4) Fail("level must be 0..4");
                doc.layers.push_back({kind=="water",tier,attr(L"d")});
            } else if (name==L"circle" && attr(L"data-type")=="ramp") {
                if (doc.ramps.size()>=256) Fail("too many ramp requests");
                RampRequest ramp{{Integer(attr(L"data-x")),Integer(attr(L"data-y"))},{}};
                if (const auto lanes=attr(L"data-lanes"); !lanes.empty()) {
                    ramp.lanes=Integer(lanes);
                    if (*ramp.lanes<0) Fail("invalid drawn ramp width");
                }
                if (const auto ends=attr(L"data-ends"); !ends.empty()) {
                    Numbers coords{ends};
                    const auto first=ReadProjectedPoint(coords,doc.width);
                    const auto last=ReadProjectedPoint(coords,doc.width);
                    if (!coords.End() || !ramp.lanes) Fail("invalid drawn ramp endpoints");
                    ramp.arc.push_back(first);
                    const auto via=attr(L"data-via");
                    Numbers points{via};
                    while (!points.End()) ramp.arc.push_back(ReadProjectedPoint(points,doc.width));
                    ramp.arc.push_back(last);
                } else if (!attr(L"data-via").empty()) Fail("invalid drawn ramp endpoints");
                doc.ramps.push_back(std::move(ramp));
            } else if (name==L"polyline") {
                const auto kind=attr(L"data-type");
                if (kind!="highway" && kind!="trail") Fail("unknown road material");
                if (doc.roads.size()>=256) Fail("too many road requests");
                doc.roads.push_back({kind=="highway",attr(L"points"),attr(L"data-nodes")});
            } else if (name==L"circle" && attr(L"data-type")=="start") {
                doc.markers.emplace_back(Integer(attr(L"data-x")),Integer(attr(L"data-y")));
            } else if (name!=L"rect" || attr(L"data-type")!="background")
                Fail("unsupported terrain element");
        }
    }
    if (hr!=S_FALSE || !root) Fail("malformed XML or prohibited DTD");
    if (doc.preview) {
        if (!std::ranges::all_of(bands,[](bool b){return b;})) Fail("not a NewGenerator plan, guides or terrain SVG");
        doc.players=int(doc.markers.size());
    }
    if (doc.width<12 || doc.height<12 || doc.width>499 || doc.height>499 || doc.width+doc.height>=512)
        Fail("invalid map dimensions");
    if (!doc.preview) {
        Numbers values{doc.viewBox};
        if (values.Read()!=0 || values.Read()!=0 || values.Read()!=2*doc.width ||
            values.Read()!=2*doc.height || !values.End()) Fail("viewBox must be 0 0 2*width 2*height");
    }
    if (doc.players<0 || doc.players>8 || (!doc.markers.empty() && int(doc.markers.size())!=doc.players))
        Fail("inconsistent player count");
    return doc;
}

// Old plan previews encode disjoint horizontal runs in map coordinates.
// Read those paths only. Text, roads, cliffs, bridge symbols and marker
// paint must never cut holes in the source regions.
Rows PreviewRows(const MapDomain& map,Numbers p) {
    Rows rows;
    while (!p.End()) {
        p.Need('M');
        const int first=p.Integer(),y=p.Integer();
        p.Need('H');
        const int past=p.Integer();
        p.Need('v');
        if (p.Integer()!=1) Fail("invalid preview row height");
        p.Need('H');
        if (p.Integer()!=first || first>=past || !map.Contains({first,y}) || !map.Contains({past-1,y}))
            Fail("invalid preview row");
        p.Need('Z');
        rows.push_back({y,first,past});
    }
    return rows;
}

// Intersect projected polygons with map scanlines at cell centres.
// Half-open edges and even-odd parity give a single shared interface
// for holes, adjacent polygons and vertices on a scanline.
Rows PolygonRows(const MapDomain& map,Numbers p,std::size_t& budget,int layer) {
    struct Vertex { double x,y; };
    auto point=[&]() {
        const auto u=p.Read(),v=p.Read()+1.5;
        return Vertex{(u+v)*.5,(v-u)*.5+map.Width()};
    };
    // The editable margin may contain entire contours. Ignore them in
    // the map intersection, but continue to diagnose sub-cell strokes
    // inside the paper. Clip a segment against the open viewBox.
    const auto crosses=[&](Vertex a,Vertex b) {
        double begin=0,end=1;
        const auto clip=[&](double v,double delta,int size) {
            if (delta==0) return v>0 && v<size;
            auto first=-v/delta,past=(size-v)/delta;
            if (first>past) std::swap(first,past);
            begin=std::max(begin,first);
            end=std::min(end,past);
            return begin<end;
        };
        const double dx=b.x-a.x,dy=b.y-a.y;
        return clip(a.x-a.y+map.Width(),dx-dy,2*map.Width()) &&
            clip(a.x+a.y-map.Width()-1.5,dx+dy,2*map.Height());
    };
    bool onPaper=false;
    std::vector<std::vector<double>> cuts(map.Extent());
    auto edge=[&](Vertex a,Vertex b) {
        onPaper=onPaper || crosses(a,b);
        if (a.y>b.y) std::swap(a,b);
        const int stop=std::min(map.Extent(),int(std::ceil(b.y-.5)));
        for (int y=std::max(1,int(std::ceil(a.y-.5)));y<stop;++y) {
            if (!budget) Fail("too many scanline intersections");
            --budget;
            cuts[y].push_back(a.x+(b.x-a.x)*((y+.5-a.y)/(b.y-a.y)));
        }
    };
    if (p.End()) Fail("empty terrain path");
    while (!p.End()) {
        p.Need('M');
        const auto first=point();
        auto prev=first;
        int count=1;
        while (!p.Take('Z') && !p.Take('z')) {
            p.Take('L');
            const auto next=point();
            edge(prev,next);
            prev=next;
            ++count;
        }
        if (count<3) Fail("polygon needs at least three vertices");
        edge(prev,first);
    }
    Rows rows;
    for (int y=1;y<map.Extent();++y) {
        auto& xs=cuts[y];
        std::ranges::sort(xs);
        if (xs.size()%2) Fail("unpaired polygon crossing");
        const auto [lo,hi]=map.AxisRange(y);
        for (std::size_t i=0;i<xs.size();i+=2) {
            const int first=std::max(lo,int(std::ceil(xs[i]-.5)));
            const int past=std::min(hi+1,int(std::ceil(xs[i+1]-.5)));
            if (first<past) rows.push_back({y,first,past});
        }
    }
    if (rows.empty() && onPaper) Fail("path "+std::to_string(layer)+" misses the map or is too small");
    return UnionRegionSpans(std::move(rows));
}

// Resolve the SVG painter order on intervals, then discard it. A tier
// owns all higher faces too, so two adjacent heights share a single arc.
struct Faces {
    std::array<Rows,5> water;
    std::array<Rows,4> terraces;
    // Water that actually overlies a drawn plateau of its own height.
    // The visible tier alone includes the water and cannot prove support.
    std::array<Rows,4> supported;
};
Faces Overlay(const Document& doc,const MapDomain& map) {
    struct Event { int x,id,delta; auto operator<=>(const Event&) const = default; };
    std::vector<std::vector<Event>> lines(map.Extent());
    std::size_t budget=2000000;
    if (doc.layers.size()>4096) Fail("too many layers");
    for (int i=0;i<int(doc.layers.size());++i) {
        const auto& layer=doc.layers[i];
        const auto rows=doc.preview ? PreviewRows(map,{layer.d}) : PolygonRows(map,{layer.d},budget,i+1);
        for (auto r:rows) {
            lines[r.y].push_back({r.first,i,1});
            lines[r.y].push_back({r.past,i,-1});
        }
    }
    Faces faces;
    for (int y=1;y<map.Extent();++y) {
        const auto [lo,hi]=map.AxisRange(y);
        auto& events=lines[y];
        std::ranges::sort(events);
        int from=lo;
        std::set<int> active,land;
        for (auto [x,id,delta]:events) {
            if (from<x && !active.empty()) {
                const auto& layer=doc.layers[*active.rbegin()];
                if (layer.wet) {
                    faces.water[layer.tier].push_back({y,from,x});
                    if (layer.tier && !land.empty() && doc.layers[*land.rbegin()].tier>=layer.tier)
                        faces.supported[layer.tier-1].push_back({y,from,x});
                }
                for (int k=0;k<layer.tier;++k) faces.terraces[k].push_back({y,from,x});
            }
            if (doc.preview && ((from<x && active.size()!=1) || (delta>0 && active.contains(id))))
                Fail("overlap or gap in preview bands at row "+std::to_string(y));
            if (delta>0) active.insert(id);
            else active.erase(id);
            if (!doc.preview && !doc.layers[id].wet) {
                if (delta>0) land.insert(id);
                else land.erase(id);
            }
            from=x;
        }
        if (doc.preview && from!=hi+1) Fail("incomplete preview row "+std::to_string(y));
    }
    return faces;
}
std::string At(Point p) { return " at ("+std::to_string(p.x)+","+std::to_string(p.y)+")"; }

// Legacy previews use one colour for every water level. The directed
// outlet edges still separate the two owners and point down one tier.
// Propagate their differences before outlining the dry terraces.
void RecoverLevels(Faces& faces,const Document& doc,const MapDomain& map) {
    if (doc.lips.empty() && doc.waterLevels.empty()) return;
    auto rows=UnionRegionSpans(std::move(faces.water[0]));
    faces.water[0].clear();
    if (doc.lips.size()>4096) Fail("too many drop edges");
    auto parts=RegionComponents(rows,doc.lips);
    if (parts.size()>4096) Fail("too many water regions");
    const auto owner=[&](Point p) {
        for (std::size_t i=0;i<parts.size();++i) if (Covers(parts[i],p)) return i;
        Fail("waterfall ends outside water"+At(p));
    };
    std::vector<std::map<std::size_t,int>> links(parts.size());
    for (auto e:doc.lips) {
        if (!e.InMap(map)) Fail("waterfall outside map");
        const auto hi=owner(e.high),lo=owner(e.Low());
        if (hi==lo || (links[hi].contains(lo) && links[hi].at(lo)!=-1))
            Fail("inconsistent waterfall direction or open lip"+At(e.high));
        links[hi][lo]=-1;
        links[lo][hi]=1;
    }
    std::vector<std::optional<int>> levels(parts.size()),datum(parts.size());
    for (auto [at,z]:doc.waterLevels) {
        if (!map.Contains(at)) Fail("water level outside map"+At(at));
        auto& known=datum[owner(at)];
        if (known && *known!=z) Fail("inconsistent water level"+At(at));
        known=z;
    }
    for (std::size_t i=0;i<parts.size();++i) {
        if (levels[i]) continue;
        std::vector<std::size_t> connected{i};
        levels[i]=0;
        int bottom=0;
        for (std::size_t next=0;next<connected.size();++next) {
            const auto id=connected[next];
            for (auto [peer,delta]:links[id]) {
                const int z=*levels[id]+delta;
                if (levels[peer]) {
                    if (*levels[peer]!=z) Fail("contradictory water levels");
                } else {
                    levels[peer]=z;
                    bottom=std::min(bottom,z);
                    connected.push_back(peer);
                }
            }
        }
        std::optional<int> offset;
        for (auto id:connected) if (datum[id]) {
            const int shift=*datum[id]-*levels[id];
            if (offset && *offset!=shift) Fail("water level contradicts drop directions");
            offset=shift;
        }
        for (auto id:connected) {
            const int z=*levels[id]+offset.value_or(-bottom);
            if (z<0 || z>4) Fail("water level outside 0..4");
            const auto& part=parts[id];
            faces.water[z].insert(faces.water[z].end(),part.begin(),part.end());
            for (int k=0;k<z;++k)
                faces.terraces[k].insert(faces.terraces[k].end(),part.begin(),part.end());
        }
    }
}

// Both document formats now have the same water faces. Use their shared
// rims as the sole source of drops, including several outlets of one cut.
// Only actual river terminals survive a preview, not the old centreline.
auto WaterContacts(const MapDomain& map,const WaterPlan& water) {
    using Pair=std::pair<std::size_t,std::size_t>;
    std::map<RimEdge,std::size_t> incident;
    std::map<Pair,std::vector<RimEdge>> cuts;
    for (std::size_t id=0;id<water.regions.size();++id) {
        const auto& body=water.regions[id];
        for (const auto& rim:body.rims) for (auto e:rim.Edges()) if (e.InMap(map)) {
            // Water lies on the left. The lower body's edge has the
            // upper water on the right, exactly the native flow sense.
            const RimEdge back{e.Low(),e.outward^2};
            if (auto peer=incident.find(back);peer!=incident.end()) {
                const auto lo=peer->second;
                if (body.level!=water.regions[lo].level+4) Fail("invalid water step"+At(e.Low()));
                cuts[{id,lo}].push_back(back);
            }
            incident.emplace(e,id);
        }
    }
    return cuts;
}

// A freehand seam can cross several grid directions or cover only
// one edge. Partition the two visible faces about the middle of their
// contact, leaving a straight opening and dry shoulders for the ordinary
// drop planner. The source rings in the editable SVG are never rewritten.
void AlignWaterContacts(const MapDomain& map,WaterPlan& water,Faces& faces,const std::filesystem::path& stages)
{
    using Rims=std::vector<Contour>;
    using enum RimOperation;
    const auto combine=[](const Rims& a,const Rims& b,RimOperation op) {
        return CombineRegionRims(a,b,op);
    };
    const auto cuts=WaterContacts(map,water);
    std::ofstream report;
    if (!stages.empty() && !cuts.empty()) {
        report.exceptions(std::ios::badbit|std::ios::failbit);
        report.open(stages/"svg-water-contacts.tsv");
        report<<"upper\tlower\tphase\tface\ty\tfirst\tpast\n";
    }
    for (const auto& [pair,edges]:cuts) {
        auto& upper=water.regions[pair.first];
        auto& lower=water.regions[pair.second];
        auto& terrace=faces.terraces[upper.level/4-1];
        terrace=UnionRegionSpans(std::move(terrace));
        const auto record=[&](const char* phase) {
            if (!report.is_open()) return;
            const auto write=[&](const char* face,const Rows& rows) {
                for (auto [y,a,b]:rows) report<<pair.first+1<<'\t'<<pair.second+1<<'\t'<<phase<<'\t'<<face
                    <<'\t'<<y<<'\t'<<a<<'\t'<<b<<'\n';
            };
            write("upper",MapInterior(map,upper.rims));
            write("lower",MapInterior(map,lower.rims));
            write("shelf",terrace);
        };
        record("drawn");
        Point normal{};
        // The stored lip points from e.high down to e.Low(). Measure
        // the longitudinal coordinate in the opposite (upstream) direction.
        for (auto e:edges) normal=normal-Direction[e.outward];
        if (!normal.x && !normal.y) Fail("water levels need an open contact"+At(edges.front().high));
        const bool horizontal=std::abs(normal.y)>std::abs(normal.x);
        const int sign=(horizontal ? normal.y : normal.x)>0 ? 1 : -1;
        const auto across=[&](Point p) { return horizontal ? p.x : p.y; };
        const auto up=[&](Point p) { return sign*(horizontal ? p.y : p.x); };
        int left=map.Extent(),past=0,minV=map.Extent(),maxV=-map.Extent();
        for (auto e:edges) for (auto p:{e.high,e.Low()}) {
            left=std::min(left,across(p));
            past=std::max(past,across(p)+1);
            minV=std::min(minV,up(p));
            maxV=std::max(maxV,up(p));
        }
        // Respect existing straight openings, including a hand-drawn
        // island. On an exposed upper shore only the dry apron is missing.
        const bool straight=maxV==minV+1 && std::ranges::all_of(edges,[&](RimEdge e) {
            return up(e.high)>up(e.Low());
        });
        const bool separated=straight && int(edges.size())<past-left;
        const bool fit=straight && (separated || (past-left>=MinimumDropChannel && past-left<=MaximumDropChannel));
        const auto exposed=[&](const Rims& rims) {
            for (const auto& r:rims) for (auto e:r.Edges())
                if (map.Contains(e.high) && !Covers(terrace,e.high) && !Covers(lower.rims,e.high))
                    return true;
            return false;
        };
        if (fit && !exposed(upper.rims)) continue;

        const int plane=minV+(maxV-minV+1)/2;
        const int width=fit ? past-left : std::clamp(past-left,2*MinimumDropChannel,MaximumDropChannel);
        const int start=left+(past-left-width)/2;
        const int stop=start+width;
        constexpr int bank=MinimumPlateauSection;
        const auto at=[&](int u,int v) {
            const int n=sign*(plane+v);
            return horizontal ? Point{u,n} : Point{n,u};
        };
        const auto box=[&](int first,int end,int begin,int last) {
            const auto a=at(first,begin),b=at(end-1,last-1);
            Rows rows;
            for (int y=std::max(1,std::min(a.y,b.y));y<=std::min(map.Extent()-1,std::max(a.y,b.y));++y) {
                const auto [lo,hi]=map.AxisRange(y);
                const int l=std::max(lo,std::min(a.x,b.x)),r=std::min(hi,std::max(a.x,b.x));
                if (l<=r) rows.push_back({y,l,r+1});
            }
            return OutlineRegionSpans(rows,true);
        };
        const int lo=std::min(start,left)-bank,hi=std::max(stop,past)+bank;
        const int reach=std::max({bank,plane-minV+1,maxV-plane+2});
        if (!map.Contains(at(start-1,-1)) || !map.Contains(at(stop,0)))
            Fail("water contact too near map boundary"+At(edges.front().high));
        const auto top=box(lo,hi,0,reach),bottom=box(lo,hi,-reach,0);
        if (fit) {
            // The shared wet interval can be straight while the upper
            // bank still projects past either end. Keep the opening and
            // its dividers, and clear just the upper edge facing the dry
            // approach below. Those cells already belong to the shelf.
            const auto shoulders=combine(box(start-CliffPortApproach,stop+CliffPortApproach,0,1),
                box(start,stop,0,1),Subtract);
            upper.rims=CombineRegionRims(upper.rims,shoulders,Subtract,false);
        } else {
            // Trim each basin on its own side. Transferring the entire
            // overlap across the plane would produce isolated pockets at
            // oblique shoulders, especially when the drawing order changes.
            const auto rejoin=[&](WaterBody& region,const Rims& other,int v) {
                const auto neck=box(lo,hi,std::min(0,v*bank),std::max(0,v*bank));
                const auto channel=box(start,stop,std::min(0,v*reach),std::max(0,v*reach));
                const auto outside=combine(region.rims,combine(other,neck,Join),Subtract);
                region.rims=CombineRegionRims(outside,channel,Join,false);
            };
            rejoin(upper,bottom,1);
            rejoin(lower,top,-1);
        }
        // Only the separating tier changes. Retain the original land away
        // from the two shores, including the rest of the parent terrace.
        auto shelf=OutlineRegionSpans(terrace,true);
        const auto shoulders=ExpandRegionRims(map,upper.rims,bank,false);
        shelf=combine(shelf,combine(shoulders,top,Join),Join);
        shelf=combine(shelf,bottom,Subtract);
        // A tilted upper bank can extend around the back of the adjusted
        // shoulder. Retain the dry apron there up to the lip itself.
        shelf=combine(shelf,ExpandRegionRims(map,upper.rims,CliffPortApproach,false),Join);
        const auto apron=box(start-CliffPortApproach,stop+CliffPortApproach,-reach,0);
        shelf=combine(shelf,combine(apron,lower.rims,Join),Subtract);
        terrace=MapInterior(map,shelf);
        record("joined");
        for (const auto* body:{&upper,&lower})
            if (RegionComponents(MapInterior(map,body->rims)).size()!=1)
                Fail("water contact would separate a basin"+At(edges.front().high));
    }
}

// A freehand lake can graze the cliff or run slightly past it even
// without a downstream contact. Extend the dry bank only where the
// original plateau under this lake is within the normal port approach.
// Do not create a platform for floating water or span a lower water body.
void SupportLakeBanks(const MapDomain& map,const WaterPlan& water,const CurveRegionValues& owners,Faces& faces)
{
    using enum RimOperation;
    for (const auto& body:water.regions) if (body.level) {
        const auto tier=body.level/4-1;
        auto& shelf=faces.terraces[tier];
        const auto& supported=faces.supported[tier];
        if (supported.empty()) continue;
        std::vector<Point> exposed;
        bool drop=false;
        for (const auto& rim:body.rims) for (auto e:rim.Edges()) if (e.InMap(map)) {
            if (owners[map.Index(e.high)]) drop=true;
            else if (!Covers(shelf,e.high)) exposed.push_back(e.Low());
        }
        if (drop || exposed.empty()) continue; // paired shores belong to AlignWaterContacts
        const auto bed=CombineRegionRims(body.rims,OutlineRegionSpans(UnionRegionSpans(supported),true),Intersect);
        if (bed.empty()) continue;
        const auto reach=MapInterior(map,ExpandRegionRims(map,bed,CliffPortApproach,false));
        if (!std::ranges::all_of(exposed,[&](Point p) { return Covers(reach,p); })) continue;
        auto bank=ExpandRegionRims(map,OutlineCellRegion(exposed,true),CliffPortApproach,false);
        // Keep any dry gap between lakes. It can be narrower than the
        // preferred bank, but it is not permission to join their water.
        if (tier) bank=CombineRegionRims(bank,OutlineRegionSpans(
            UnionRegionSpans(faces.terraces[tier-1]),true),Intersect);
        std::set<int> below;
        for (const auto [y,a,b]:MapInterior(map,bank)) for (int x=a;x<b;++x) {
            const auto id=owners[map.Index({x,y})];
            if (id && water.regions.at(id-1).level<body.level) below.insert(id);
        }
        for (int id:below) bank=CombineRegionRims(bank,water.regions[id-1].rims,Subtract);
        const auto patch=MapInterior(map,bank);
        shelf.insert(shelf.end(),patch.begin(),patch.end());
        shelf=UnionRegionSpans(std::move(shelf));
    }
}

void LinkReaches(const MapDomain& map,WaterPlan& water,std::span<const RimEdge> expected) {
    auto cuts=WaterContacts(map,water);
    std::set<RimEdge> actual;
    if (!expected.empty()) for (const auto& [pair,edges]:cuts) actual.insert(edges.begin(),edges.end());
    if (!expected.empty() && (actual.size()!=expected.size() || !std::ranges::all_of(expected,
        [&](auto e){return actual.contains(e);}))) Fail("source and recovered waterfall seams disagree");
    std::vector<std::vector<Point>> inlets(water.regions.size());
    std::vector<std::optional<Point>> outlets(water.regions.size());
    for (auto& [pair,lip]:cuts) {
        const auto [hi,lo]=pair;
        const auto dir=lip.front().outward;
        const Point along=dir%2 ? Point{0,1} : Point{1,0};
        const auto station=[&](Point p){return p.x*along.x+p.y*along.y;};
        std::ranges::sort(lip,{},[&](auto e){return station(e.high);});
        const auto start=lip.front().high;
        if (outlets[hi]) Fail("multiple downstream water bodies"+At(start));
        std::size_t first=0,best=0,length=0;
        for (std::size_t i=0;i<lip.size();++i) {
            const auto p=lip[i].high;
            if (lip[i].outward!=dir || (i && station(p)<=station(lip[i-1].high)+1 && lip[i-1].high+along!=p))
                Fail("waterfall requires a straight shared edge"+At(p));
            if (i && lip[i-1].high+along!=p) {
                // The dry fragment between two openings is a real
                // divider. Keep its complete shoreline for final checks.
                const auto middle=lip[i-1].high+along;
                auto united=CombineRegionRims(water.regions[hi].rims,water.regions[lo].rims,
                    RimOperation::Join,false);
                const auto island=std::ranges::find_if(united,[&](const auto& rim) {
                    return std::ranges::any_of(rim.Edges(),[&](auto e){return e.high==middle;});
                });
                // A bend between two straight lips is legal only when
                // both inner ends bound the same dry component.
                if (island==united.end() || !std::ranges::any_of(island->Edges(),
                    [&](auto e){return e.high==p-along;})) Fail("missing waterfall divider"+At(middle));
                water.dropIslands.push_back(*island);
                first=i;
            }
            if (i+1-first>length) { best=first; length=i+1-first; }
        }
        const auto end=lip[best+length/2];
        outlets[hi]=end.high;
        inlets[lo].push_back(end.Low());
        water.drops.emplace_back(hi,lo);
        water.regions[hi].system=water.regions[lo].system;
    }
    for (std::size_t i=0;i<water.regions.size();++i) {
        auto& river=water.regions[i];
        if (inlets[i].empty() && !outlets[i]) continue;
        for (auto p:inlets[i]) {
            if (river.course.empty()) river.course.push_back(p);
            else river.joinedRivers.push_back({p});
        }
        if (outlets[i]) {
            river.kind=WaterKind::River;
            river.course.push_back(*outlets[i]);
        }
    }
}
} // namespace

TerrainDesign ReadTerrainSvg(const std::filesystem::path& file,const std::filesystem::path& stages) {
    auto doc=Load(file);
    const MapDomain map(doc.width,doc.height);
    auto faces=Overlay(doc,map);
    RecoverLevels(faces,doc,map);
    WaterPlan water;
    for (int k=0;k<int(faces.water.size());++k) {
        const auto rows=UnionRegionSpans(std::move(faces.water[k]));
        for (const auto& part:RegionComponents(rows)) {
            if (water.regions.size()>=4096) Fail("too many water regions");
            auto rims=OutlineRegionSpans(part,false);
            if (rims.empty()) Fail("ambiguous water boundary");
            bool open=false;
            for (const auto& rim:rims) for (auto e:rim.Edges()) {
                if (!e.InMap(map)) open=true;
            }
            WaterBody body{open ? WaterKind::Coast : WaterKind::Lake,{},std::move(rims),{},{},{}};
            body.level=k*4;
            body.system=water.regions.size()+1;
            water.regions.push_back(std::move(body));
        }
    }
    if (!doc.preview && water.regions.size()>1) AlignWaterContacts(map,water,faces,stages);
    const auto owners=DescribeWaterOwners(map,water);
    if (!doc.preview) SupportLakeBanks(map,water,owners,faces);
    int base=0;
    std::vector<RegionGuide> regions{{0,0,{}}};
    std::set<RimEdge> boundaries;
    for (auto& tier:faces.terraces) {
        if (tier.empty()) break;
        auto rows=UnionRegionSpans(std::move(tier));
        if (RegionArea(map,rows)==(2*map.Width()-1)*map.Height()) { base+=4; continue; }
        auto rims=OutlineRegionSpans(rows,true);
        if (rims.empty()) Fail("ambiguous highland boundary");
        for (const auto& rim:rims) for (const auto e:rim.Edges())
            if (e.InMap(map) && !boundaries.insert(e).second)
                Fail("unseparated cliff tiers"+At(e.high));
        regions.push_back({regions.size()-1,4,std::move(rims)});
    }
    for (const auto& body:water.regions) if (body.level)
        for (const auto& rim:body.rims) for (auto e:rim.Edges())
            if (e.InMap(map) && !owners[map.Index(e.high)] && boundaries.contains({e.Low(),e.outward^2}))
                Fail("water above adjacent land"+At(e.Low()));
    LinkReaches(map,water,doc.lips);
    TerrainDesign result{HeightField(doc.width,doc.height,base),std::move(regions),{},{},doc.players,doc.preview,{}};
    water.sharedEdges=water.SharedBanks(map,result.regions);
    RebuildWaterGuides(result.domain,water);
    if (!water.regions.empty() && water.shores.empty()) Fail("water covers the whole map");
    water.target=water.area;
    result.water=std::move(water);
    if (doc.gameplay) {
        auto& layout=*doc.gameplay;
        std::size_t budget=2000000,remaining=2000000;
        std::map<Point,std::string> pinned;
        for (auto* objects:{&layout.starts,&layout.ore,&layout.tech}) for (auto& obj:*objects) {
            if (!obj.owner.empty()) {
                const auto owner=std::ranges::find(layout.starts,obj.owner,&GameplayObject::id);
                if (owner==layout.starts.end()) Fail(obj.id+" unknown player reference "+obj.owner);
                obj.player=owner->player;
            }
            if (obj.exact) {
                const auto p=obj.sites.front();
                const auto claim=[&](Point cell) {
                    if (!map.Contains(cell)) Fail(obj.id+" outside map"+At(cell));
                    if (owners[map.Index(cell)]) Fail(obj.id+" on water"+At(cell));
                    const auto [it,added]=pinned.emplace(cell,obj.id);
                    if (!added) Fail(obj.id+" overlaps "+it->second+At(cell));
                };
                if (obj.building.empty()) claim(p);
                else for (auto cell:std::ranges::find(TechTypes,obj.building,&TechType::name)->Foundation(p)) claim(cell);
            } else {
                Rows rows;
                try { rows=PolygonRows(map,{obj.path},budget,1); }
                catch (const std::exception& e) { Fail(obj.id+" "+e.what()); }
                for (auto row:rows) for (int x=row.first;x<row.past;++x) {
                    if (!remaining--) Fail("gameplay area too large");
                    obj.sites.push_back({x,row.y});
                }
                if (obj.sites.empty()) Fail(obj.id+" empty area");
                if (std::ranges::all_of(obj.sites,[&](Point p){return owners[map.Index(p)]!=0;}))
                    Fail(obj.id+" on water"+At(obj.sites.front()));
            }
        }
        result.sketch.gameplay=std::move(doc.gameplay);
    }
    for (const auto& ramp : doc.ramps) {
        if (!map.Contains(ramp.target)) Fail("ramp outside map"+At(ramp.target));
        for (auto p:ramp.arc)
            if (!map.Contains(p.Cell())) Fail("ramp outside map"+At(p.Cell()));
        result.sketch.ramps.push_back(ramp);
    }
    const auto readGuide=[&](std::string_view points) {
        std::vector<Point> guide;
        Numbers coords{points};
        while (!coords.End()) {
            const auto p=ReadProjectedPoint(coords,map.Width()).Cell();
            if (guide.empty() || guide.back()!=p) guide.push_back(p);
            if (guide.size()>8192) Fail("road guide too long");
        }
        if (guide.size()<2) Fail("a road needs two distinct points");
        return guide;
    };
    for (const auto& [highway,points,nodes] : doc.roads) {
        auto guide=readGuide(points);
        if (highway && !nodes.empty()) {
            // Discard legacy spline rounding of explicit grid corners,
            // including samples that swung outside the canvas.
            auto anchors=readGuide(nodes);
            if (FollowsGridAxes(anchors) || std::ranges::any_of(guide,[&](Point p){return !map.Contains(p);}))
                guide=std::move(anchors);
        }
        result.sketch.roads.push_back({highway,std::move(guide)});
    }
    ProjectDrawnRoads(map,result.sketch.roads);
    for (auto [u,v]:doc.markers) {
        Point p{int(u),int(v)};
        if (doc.preview) {
            const auto dx=(u-20)*map.Width()/500.-map.Width();
            const auto dy=(v-64)*map.Width()/500.+map.Width()-1;
            p={int(std::lround((dy+dx)/2)),int(std::lround((dy-dx)/2))};
        }
        if (!map.Contains(p)) Fail("start outside map"+At(p));
        result.starts.push_back(p);
        if (result.sketch.gameplay) result.sketch.gameplay->hints.push_back(p);
    }
    return result;
}

void WriteTerrainSvg(const std::filesystem::path& file,const HeightField& map,
    std::span<const RegionGuide> regions,const WaterPlan& water,std::span<const StartPlan::Slot> seats,const TerrainSketch* sketch) {
    if (!file.parent_path().empty()) std::filesystem::create_directories(file.parent_path());
    std::ofstream out(file);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    const int w=map.Width(),h=map.Height();
    const auto* layout=sketch && sketch->gameplay ? &*sketch->gameplay : nullptr;
    out<<"<svg xmlns=\"http://www.w3.org/2000/svg\" data-terrain-version=\""<<(layout?2:1)<<"\" data-width=\""<<w
       <<"\" data-height=\""<<h<<"\" data-players=\""<<seats.size()<<"\""
       <<" viewBox=\"0 0 "<<2*w<<" "<<2*h<<"\">\n"
       <<"<rect data-type=\"background\" width=\"100%\" height=\"100%\" fill=\""<<palette[1]<<"\"/>\n";
    if (layout) {
        out<<"<metadata data-type=\"options\"";
        for (const auto& [key,value]:layout->options) out<<" data-"<<key<<"=\""<<value<<'"';
        out<<" data-start-fill=\""<<(layout->startFill?"auto":"none")<<"\" data-ore-fill=\""
           <<(layout->oreFill?"auto":"none")<<'"';
        // Omitted tech options inherit the CLI default. Writing an explicit
        // auto flag in that case would enable technology on the next import.
        if (!layout->techFill || layout->options.contains("tech"))
            out<<" data-tech-fill=\""<<(layout->techFill?"auto":"none")<<'"';
        out<<"/>\n";
    }
    auto paint=[&](std::span<const Contour> rims,int level,bool wet) {
        if (level<0 || level>16 || level%4) Fail("cannot export non-tiered elevation");
        if (rims.empty()) return;
        out<<"<path data-type=\""<<(wet?"water":"land")<<"\" data-level=\""<<level/4
           <<"\" fill=\""<<(wet ? waterColors[level/4] : palette[1+level/4])<<"\" fill-rule=\"evenodd\" d=\"";
        for (const auto& rim:rims) {
            if (!rim.closed || rim.Edges().empty()) Fail("cannot export open region");
            int last=-1;
            for (const auto e:rim.Edges()) {
                if (last==e.outward) continue;
                const auto p=e.Start();
                out<<(last<0 ? 'M' : 'L')<<p.x-p.y+w<<' '<<p.x+p.y-w-1.5;
                last=e.outward;
            }
            out<<'Z';
        }
        out<<"\"/>\n";
    };
    if (map.BaseLevel()) paint(MapRims(map),map.BaseLevel(),false);
    std::vector<int> levels(regions.size(),map.BaseLevel());
    for (std::size_t i=1;i<regions.size();++i) {
        levels[i]=levels.at(regions[i].parent)+regions[i].heightDifference;
        paint(regions[i].rims,levels[i],false);
    }
    for (const auto& body:water.regions) paint(body.rims,body.level,true);
    if (sketch) {
        for (const auto& road:sketch->roads) {
            out<<"<polyline data-type=\""<<(road.highway ? "highway" : "trail")
               <<"\" fill=\"none\" stroke=\""<<(road.highway ? "#61656b" : "#a77749")<<"\" points=\"";
            for (const auto& [x,y]:road.guide) out<<x-y+w<<','<<x+y-w-.5<<' ';
            out<<"\"/>\n";
        }
        out.precision(12);
        for (const auto& [target,lanes,arc]:sketch->ramps) {
            const auto [x,y]=target;
            out<<"<circle data-type=\"ramp\" data-x=\""<<x<<"\" data-y=\""<<y<<"\"";
            if (lanes) out<<" data-lanes=\""<<*lanes<<"\"";
            if (!arc.empty()) {
                const auto write=[&](SketchPoint p) { out<<p.x-p.y+w<<','<<p.x+p.y-w-.5; };
                out<<" data-ends=\"";
                write(arc.front()); out<<' '; write(arc.back()); out<<'"';
                if (arc.size()>2) {
                    out<<" data-via=\"";
                    for (std::size_t i=1;i+1<arc.size();++i) { if (i>1) out<<' '; write(arc[i]); }
                    out<<'"';
                }
            }
            out<<" cx=\""<<x-y+w<<"\" cy=\""<<x+y-w-.5<<"\" r=\"2\" fill=\"#ffbc67\"/>\n";
        }
    }
    if (layout) {
        for (const auto* group:{&layout->starts,&layout->ore,&layout->tech}) for (const auto& item:*group) {
            out<<(item.exact?"<circle":"<path")<<" id=\""<<item.id<<"\" data-type=\"";
            if (group==&layout->starts) out<<"start\" data-player=\""<<item.player<<"\" fill=\"#193955\"";
            if (group==&layout->tech) out<<"tech\" data-building=\""<<item.building<<"\" data-count=\""<<item.count<<"\" fill=\"#a74825\"";
            if (group==&layout->ore) {
                out<<"ore\" data-resource=\""<<(item.gems?"gems":"ore")<<"\" fill=\""<<(item.gems?"#923490":"#bd8418")<<'"';
                if (item.pillars) out<<" data-pillars=\""<<item.pillars<<'"';
                if (item.value) out<<" data-value=\""<<item.value<<'"';
                if (item.cells) out<<" data-cells=\""<<item.cells<<'"';
            }
            if (!item.owner.empty()) out<<" data-for=\""<<item.owner<<'"';
            if (item.exact) {
                const auto [x,y]=item.sites.front();
                out<<" data-placement=\"exact\" cx=\""<<x-y+w<<"\" cy=\""<<x+y-w-.5<<"\" r=\"3\"";
            } else out<<" fill-rule=\"evenodd\" fill-opacity=\".4\" d=\""<<item.path<<'"';
            out<<"/>\n";
        }
    }
    // Auto-generated seats must not become authored hints on a v2 round-trip.
    for (std::size_t i=0;i<seats.size() && (!layout || layout->hints.size()==seats.size());++i) {
        const auto [x,y]=layout ? layout->hints[i] : seats[i].target;
        out<<"<circle data-type=\"start\" data-x=\""<<x<<"\" data-y=\""<<y<<"\" cx=\""<<x-y+w
           <<"\" cy=\""<<x+y-w-.5<<"\" r=\"2\" fill=\"white\" stroke=\"#142739\"/>\n";
    }
    out<<"</svg>\n";
    out.close();
}
} // namespace NewGenerator
