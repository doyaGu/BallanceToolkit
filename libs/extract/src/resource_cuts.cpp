#include "resource_cuts.hpp"

#include "btk/core/obj.hpp"
#include "btk/core/project.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <fstream>
#include <set>

namespace btk::extract {
namespace {
using namespace btk::core;
using Box = std::array<double, 6>;
using Face = CutFace;
using Faces = std::vector<Face>;

double component(Vec3d p, int axis) { return axis == 0 ? p.x : axis == 1 ? p.y : p.z; }

double number(yyjson_val* row, size_t i) {
    auto* v = yyjson_arr_get(row, i);
    if (!yyjson_is_num(v)) throw std::runtime_error("invalid resource coordinate");
    return yyjson_get_num(v);
}

Box box_of(yyjson_val* spec, const char* field) {
    Box box{};
    auto* row = yyjson_obj_get(spec, field);
    for (size_t i = 0; i < box.size(); ++i) box[i] = number(row, i);
    return box;
}

Vec3d local(const Mat4d& m, Vec3d p, bool direction) {
    if (!direction) p = v_sub(p, {m[12], m[13], m[14]});
    auto dot = [&](int i) { return p.x*m[i] + p.y*m[i+1] + p.z*m[i+2]; };
    Vec3d v{dot(0), dot(4), dot(8)};
    return direction ? obj_unit(v) : v;
}

MeshCorner interpolate(const MeshCorner& a, const MeshCorner& b, double t) {
    auto mix = [t](Vec3d x, Vec3d y) { return v_add(x, v_scale(v_sub(y, x), t)); };
    return {mix(a.point, b.point), {a.uv.x + (b.uv.x-a.uv.x)*t, a.uv.y + (b.uv.y-a.uv.y)*t},
            obj_unit(mix(*a.normal, *b.normal))};
}

// Match clipped_in_frame: cut at all six planes, then reject remnants
// shallower than 0.15 only on planes which actually crossed the face.
void cut_face(const Face& face, const Box& box, bool clip, Faces& output) {
    std::vector<MeshCorner> poly(face.corners.begin(), face.corners.end());
    unsigned crossed = 0;
    auto depth = [&](const MeshCorner& c, int i) {
        return (component(c.point, i/2) - box[i]) * (i%2 ? -1 : 1);
    };
    for (int i = 0; i < 6; ++i) {
        if (std::all_of(poly.begin(), poly.end(), [&](auto& c) { return depth(c,i) >= 0; })) continue;
        if (!clip) return;
        crossed |= 1u << i;
        std::vector<MeshCorner> next;
        for (size_t k = 0; k < poly.size(); ++k) {
            const auto& a = poly[k];
            const auto& b = poly[(k+1)%poly.size()];
            const double da = depth(a,i), db = depth(b,i);
            if (da >= 0) next.push_back(a);
            if ((da >= 0) != (db >= 0)) next.push_back(interpolate(a,b,da/(da-db)));
        }
        if (next.size() < 3) return;
        poly.swap(next);
    }
    for (int i = 0; i < 6; ++i)
        if ((crossed & (1u << i)) && std::none_of(poly.begin(), poly.end(),
            [&](auto& c) { return depth(c,i) >= 0.15; })) return;
    for (size_t i = 2; i < poly.size(); ++i)
        output.push_back({face.material, {poly.front(), poly[i-1], poly[i]}});
}

void close_walls(Faces& faces) {
    using Point = std::array<long,3>;
    using Edge = std::pair<Point,Point>;
    auto key = [](Vec3d p) -> Point { return {std::lrint(p.x*100), std::lrint(p.y*100), std::lrint(p.z*100)}; };
    std::map<Point,Vec3d> points;
    std::map<Edge,Vec3d> boundary;
    std::set<Edge> shared;
    std::vector<Edge> ordered;
    for (const auto& f : faces) {
        const auto& c = f.corners;
        const bool top = c[0].normal->y + c[1].normal->y + c[2].normal->y > 0.9;
        const auto center = v_scale(v_add(c[0].point, v_add(c[1].point, c[2].point)), 1.0/3);
        for (int i = 0; i < 3; ++i) {
            auto a = key(c[i].point), b = key(c[(i+1)%3].point);
            points[a] = c[i].point;
            Edge edge = std::minmax(a,b);
            if (!top || !boundary.emplace(edge, center).second) shared.insert(edge);
            else ordered.push_back(edge);
        }
    }
    for (const auto& edge : ordered) {
        const auto center = boundary.at(edge);
        if (shared.contains(edge)) continue;
        auto a = points.at(edge.first), b = points.at(edge.second);
        if (std::hypot(b.z-a.z, a.x-b.x) < 1e-6) continue;
        auto n = obj_unit({b.z-a.z, 0, a.x-b.x});
        if (v_dot(n, v_sub(v_scale(v_add(a,b),0.5), center)) < 0) n = v_scale(n,-1);
        auto vertex = [&](Vec3d p, double t) -> MeshCorner {
            return {{p.x,p.y-5*t,p.z}, {t,(p.z*n.x-p.x*n.z)/5}, n};
        };
        auto wall = [&](MeshCorner x, MeshCorner y, MeshCorner z) {
            if (v_dot(v_cross(v_sub(y.point,x.point),v_sub(z.point,x.point)), n) < 0) std::swap(y,z);
            faces.push_back({"Floor_Side", {x,y,z}});
        };
        wall(vertex(a,0),vertex(b,0),vertex(b,1));
        wall(vertex(a,0),vertex(b,1),vertex(a,1));
    }
}

void chain(Faces& faces, const Faces& source, yyjson_val* recipe) {
    const Box segment = box_of(recipe,"segment"), end = box_of(recipe,"end");
    const int count = static_cast<int>(json_int(recipe,"count").value());
    const double step = json_num(recipe,"step").value();
    Faces body, cap;
    for (const auto& f : source) {
        cut_face(f,segment,false,body);
        cut_face(f,end,false,cap);
    }
    for (int i = 0; i < count; ++i) {
        const double shift = step*(i-(count-1)*0.5) - (segment[0]+segment[1])*0.5;
        for (auto f : body) {
            for (auto& c : f.corners) c.point.x += shift;
            faces.push_back(std::move(f));
        }
    }
    for (double sign : {1.,-1.}) {
        for (auto f : cap) {
            for (auto& c : f.corners) {
                c.point.x = sign*(c.point.x - (end[0]+end[1])*0.5 + step*count*0.5);
                c.point.z *= sign;
                c.normal->x *= sign;
                c.normal->z *= sign;
            }
            faces.push_back(std::move(f));
        }
    }
}
}  // namespace

Vec3d world_normal(const Mat4d& m, Vec3d n) {
    // Non-uniform scale requires the inverse transpose, including the
    // determinant sign for mirrored objects.
    const Vec3d a{m[0],m[1],m[2]}, b{m[4],m[5],m[6]}, c{m[8],m[9],m[10]};
    const auto x = v_cross(b,c), y = v_cross(c,a), z = v_cross(a,b);
    const auto det = v_dot(a,x);
    if (std::abs(det) <= 1e-12) return obj_unit(turn_vec(m,n), {});
    auto v = v_add(v_add(v_scale(x,n.x), v_scale(y,n.y)), v_scale(z,n.z));
    return obj_unit(v_scale(v,1/det), {});
}

// Match the six-place OBJ contract used by the level cutter. Deduplicate
// only after rounding, preserving independent UV and normal seams.
void write_cut(const std::filesystem::path& file, const std::vector<CutFace>& faces, std::string_view mtls) {
    std::map<std::string,size_t> vertices;
    std::map<std::string,std::string> groups;
    std::vector<std::string> order;
    std::string obj = "mtllib " + file.stem().string() + ".mtl\n";
    auto fmt = [](double v) { return std::abs(v) < 5e-7 ? 0.0 : v; };
    for (auto& f : faces) {
        const auto& c = f.corners;
        auto n = v_cross(v_sub(c[1].point,c[0].point),v_sub(c[2].point,c[0].point));
        if (v_dot(n,n) <= 1e-12) continue;
        std::string face = "f";
        for (auto& v : c) {
            auto normal = v.normal.value_or(Vec3d{0,1,0});
            std::ostringstream stream;
            stream << std::fixed << std::setprecision(6)
                   << "v " << fmt(v.point.x) << ' ' << fmt(v.point.y) << ' ' << fmt(v.point.z)
                   << "\nvt " << fmt(v.uv.x) << ' ' << fmt(v.uv.y)
                   << "\nvn " << fmt(normal.x) << ' ' << fmt(normal.y) << ' ' << fmt(normal.z) << '\n';
            auto [it,added] = vertices.emplace(stream.str(),vertices.size()+1);
            if (added) obj += it->first;
            const auto ref = std::to_string(it->second);
            face += " " + ref + "/" + ref + "/" + ref;
        }
        if (!groups.contains(f.material) && !f.material.empty()) order.push_back(f.material);
        groups[f.material] += face + "\n";
    }
    if (vertices.empty()) throw std::runtime_error("empty resource cut: " + file.string());
    obj += groups[""];
    for (auto& material : order) obj += "usemtl " + material + "\n" + groups.at(material);
    write_text_atomic(file,obj);
    std::set<std::string> seen;
    std::string mtl;
    for (auto i = mtls.find("newmtl "); i != mtls.npos;) {
        auto end = mtls.find("newmtl ",i+7);
        auto block = mtls.substr(i,end-i);
        auto name = block.substr(7,block.find_first_of(" \t\r\n",7)-7);
        if (seen.insert(std::string(name)).second) {
            if (!mtl.empty()) mtl += '\n';
            mtl += block.substr(0,block.find_last_not_of(" \t\r\n")+1);
            mtl += '\n';
        }
        i = end;
    }
    write_text_atomic(file.parent_path()/(file.stem().string()+".mtl"),mtl);
}

bool extract_cut(RetailLevels& levels, const std::filesystem::path& source, const std::filesystem::path& out,
                 const std::filesystem::path& dir, const std::string& name,
                 yyjson_val* recipe, std::map<std::string, Vec3d>& centers) {
    const auto method = json_str(recipe,"method").value();
    auto& objects = levels.objects(source);
    std::vector<std::string> names;
    size_t i, count;
    yyjson_val* item;
    yyjson_arr_foreach(yyjson_obj_get(recipe,"objects"), i, count, item) names.emplace_back(yyjson_get_str(item));
    if (auto obj = json_str(recipe,"object")) names.emplace_back(*obj);
    const bool decor = method == "decoration", repeat = method == "chain";
    const auto frame = std::string(json_str(recipe, repeat ? "object" : "frame_object").value_or(""));
    if (!decor && !objects.contains(frame)) return false;
    Faces cut;
    std::string materials;
    for (auto& key : names) {
        if (!objects.contains(key) || !objects.at(key).current_mesh) return false;
        const auto& obj = objects.at(key);
        const std::string stem = std::to_string(obj.current_mesh);
        copy_mesh_asset(levels.nmo(), source, obj.current_mesh, stem, dir);
        std::ifstream mtl(dir/(stem+".mtl"));
        std::string blocks{std::istreambuf_iterator<char>(mtl), std::istreambuf_iterator<char>()};
        if (auto i = blocks.find("newmtl "); i != std::string::npos) materials += blocks.substr(i);
        const auto& m = obj.matrix;
        const double det = m[0]*(m[5]*m[10]-m[6]*m[9]) - m[1]*(m[4]*m[10]-m[6]*m[8]) + m[2]*(m[4]*m[9]-m[5]*m[8]);
        Faces part;
        Box box{};
        if (decor) {
            auto* point = yyjson_obj_get(recipe,"point");
            double x = number(point,0), z = number(point,1), r = json_num(recipe,"reach").value();
            box = {x-r,x+r,-1e30,1e30,z-r,z+r};
        } else if (!repeat) box = box_of(recipe,"box");
        for (const auto& tri : read_obj(dir/(stem+".obj"))) {
            Face f{tri.material.value_or(""), {}};
            for (int k = 0; k < 3; ++k) {
                auto& c = f.corners[k];
                c.point = place_point(m,tri.points[k]);
                c.normal = world_normal(m,tri.normals ? (*tri.normals)[k] : Vec3d{0,1,0});
                if (tri.uvs) c.uv = (*tri.uvs)[k];
                if (!decor) {
                    const auto& mat = objects.at(frame).matrix;
                    c.point = local(mat,c.point,false);
                    c.normal = local(mat,*c.normal,true);
                }
            }
            if (det < 0) std::swap(f.corners[1], f.corners[2]);
            if (repeat) part.push_back(std::move(f));
            else cut_face(f, box, method == "clip-and-close", part);
        }
        if (repeat) chain(cut,part,recipe);
        else {
            if (method == "clip-and-close" && !name.starts_with("Floor_Stopper")) close_walls(part);
            cut.insert(cut.end(),part.begin(),part.end());
        }
    }
    if (cut.empty()) return false;
    Vec3d center{};
    if (auto* v = yyjson_obj_get(recipe,"origin")) center = {number(v,0),number(v,1),number(v,2)};
    if (decor) {
        if (auto on = json_str(recipe,"on")) {
            if (!centers.contains(std::string(*on))) return false;
            center = centers.at(std::string(*on));
        } else {
            double x0=1e30,x1=-1e30,z0=1e30,z1=-1e30,y=-1e30;
            for (auto& f : cut) for (auto& c : f.corners) {
                x0=std::min(x0,c.point.x); x1=std::max(x1,c.point.x);
                z0=std::min(z0,c.point.z); z1=std::max(z1,c.point.z);
                y=std::max(y,c.point.y);
            }
            centers[name] = center = {(x0+x1)/2,y,(z0+z1)/2};
        }
    }
    auto snap = [&](double value, int axis) {
        auto* targets = yyjson_arr_get(yyjson_obj_get(recipe,"snap"),axis);
        size_t j,n;
        yyjson_val* target;
        yyjson_arr_foreach(targets,j,n,target) {
            double v = yyjson_is_arr(target) ? number(target,0) : yyjson_get_num(target);
            double tol = yyjson_is_arr(target) ? number(target,1) : 0.06;
            if (std::abs(std::abs(value)-v) <= tol) return std::copysign(v,value);
        }
        return value;
    };
    for (auto& f : cut) {
        auto& c = f.corners;
        for (auto& v : c) {
            auto p = v_sub(v.point,center);
            v.point = {snap(p.x,0),snap(p.y,1),snap(p.z,2)};
        }
    }
    write_cut(out/(name+".obj"),cut,materials);
    return true;
}

}  // namespace btk::extract
