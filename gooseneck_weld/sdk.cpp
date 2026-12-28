#include <gooseneck_sdk/gooseneck_sdk.hpp>
#include <pcl/io/ply_io.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <chrono>
#include <filesystem>
#include <map>
#include <set>
#include <sstream>
#include <unistd.h>
#define GOOSENECK_NO_MAIN
#include "weld_extract.cpp"

namespace {
namespace fs=std::filesystem;
const std::array<std::string,8> roles{{"safe_start","weld_start","corner_1","corner_2",
 "corner_3","corner_4","weld_end","safe_end"}};
const std::array<std::string,6> fields{{"dx","dy","dz","roll","pitch","yaw"}};
using Settings=std::map<std::string,std::string>;
std::string trim(const std::string& s){
 const auto a=s.find_first_not_of(" \t\r\n");
 return a==s.npos?"":s.substr(a,s.find_last_not_of(" \t\r\n")-a+1);
}
void insert(Settings& s,const std::string& item){
 const auto eq=item.find('=');
 if(eq==item.npos)throw std::invalid_argument("Expected key=value: "+item);
 const auto k=trim(item.substr(0,eq)),v=trim(item.substr(eq+1));
 if(!s.count(k)||v.empty())throw std::invalid_argument("Unknown/empty parameter: "+k);
 s[k]=v;
}
double number(const Settings& s,const std::string& k,bool infinity=false){
 size_t n=0;const double v=std::stod(s.at(k),&n);
 if(n!=s.at(k).size()||std::isnan(v)||(!infinity&&!std::isfinite(v)))
  throw std::invalid_argument("Invalid number: "+k);
 return v;
}
bool boolean(const Settings& s,const std::string& k){
 if(s.at(k)=="true")return true;if(s.at(k)=="false")return false;
 throw std::invalid_argument("Expected true/false: "+k);
}
Settings load(const gooseneck_sdk::RunOptions& o){
 Settings s{{"gooseneck.vertical_length_mm","40"},{"gooseneck.clearance_mm","30"},
 {"gooseneck.tool_x_positive","true"},{"gooseneck.tool_z_to_body","false"},
 {"gooseneck.groove_index","1"},{"gooseneck.body_tilt_deg","0"},
 {"gooseneck.side_lean_deg","0"},{"gooseneck.orientation_mode","shared"},{"roi.enable","false"}};
 s["gooseneck.pass_mode"]="single";
 for(const std::string pass:{"a","b"}){
  const auto prefix="gooseneck.pass_"+pass;
  s[prefix+"_direction"]="forward";
  s[prefix+"_clearance_mm"]=pass=="a"?"30":"35";
  for(const auto& field:fields){
   s[prefix+"_weld_3."+field]="";
   s[prefix+"_safe_3."+field]="0";
  }
 }
 for(char a:std::string("xyz")){s[std::string("roi.min_")+a]="-inf";s[std::string("roi.max_")+a]="inf";}
 for(const auto& r:roles)for(const auto& f:fields)s["gooseneck."+r+"."+f]="0";
 if(!o.config_file.empty()){
  std::ifstream in(o.config_file);if(!in)throw std::runtime_error("Cannot open config: "+o.config_file);
  std::string line;while(std::getline(in,line)){line=trim(line.substr(0,line.find('#')));if(!line.empty())insert(s,line);}
 }
 std::set<std::string> used;
 for(const auto& item:o.parameter_overrides){const auto k=trim(item.substr(0,item.find('=')));
  if(!used.insert(k).second)throw std::invalid_argument("Duplicate parameter: "+k);insert(s,item);}
 for(const std::string pass:{"a","b"}){
  for(const auto& field:fields){
   auto& value=s.at("gooseneck.pass_"+pass+"_weld_3."+field);
   if(value.empty()) value=s.at("gooseneck.corner_2."+field);
  }
 }
 return s;
}
struct Scratch{
 fs::path path;
 explicit Scratch(const fs::path& parent){auto s=(parent/".gooseneck-XXXXXX").string();
  std::vector<char> b(s.begin(),s.end());b.push_back(0);
  if(!mkdtemp(b.data()))throw std::runtime_error("Cannot create temporary output directory");path=b.data();}
 ~Scratch(){std::error_code e;fs::remove_all(path,e);}
};
void stageInput(const fs::path& source,const fs::path& target,const Settings& s){
 pcl::PointCloud<pcl::PointXYZ> cloud;
 if(pcl::io::loadPLYFile(source.string(),cloud)<0)throw std::runtime_error("Cannot read input PLY: "+source.string());
 std::array<double,3> low{},high{};
 for(int i=0;i<3;++i){const std::string a(1,"xyz"[i]);
  low[i]=number(s,"roi.min_"+a,true);high[i]=number(s,"roi.max_"+a,true);
  if(low[i]>high[i])throw std::invalid_argument("ROI minimum exceeds maximum: "+a);}
 const bool roi=boolean(s,"roi.enable");std::vector<Row> rows;
 for(const auto& p:cloud){
  if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))continue;
  if(roi&&(p.x<low[0]||p.x>high[0]||p.y<low[1]||p.y>high[1]||p.z<low[2]||p.z>high[2]))continue;
  // Segmentation consumes XYZ only. Normals are not used by the portable core.
  rows.push_back({p.x,p.y,p.z,0,0,0});}
 if(rows.size()<1000)throw std::runtime_error("ROI has fewer than 1000 valid points; retain base and both upright faces");
 std::ofstream out(target,std::ios::binary);
 out<<"ply\nformat binary_little_endian 1.0\nelement vertex "<<rows.size()
 <<"\nproperty float x\nproperty float y\nproperty float z\nproperty float nx\nproperty float ny\nproperty float nz\nend_header\n";
 out.write(reinterpret_cast<const char*>(rows.data()),rows.size()*sizeof(Row));
 out.close();if(!out)throw std::runtime_error("Cannot stage input PLY");
}
gooseneck::Offset readOffset(const Settings& settings,const std::string& role){
 std::array<double,6> values{};
 for(size_t i=0;i<fields.size();++i){
  values[i]=number(settings,"gooseneck."+role+"."+fields[i]);
  if(std::abs(values[i])>(i<3?100:180))
   throw std::invalid_argument("Offset exceeds limit: "+role+"."+fields[i]);
 }
 return {{values[0],values[1],values[2]},{values[3],values[4],values[5]}};
}

// source indexes the original eight-point geometry even when a pass is reversed.
struct Waypoint {
 size_t source,groove;
 std::string pass,role;
 gooseneck::DisplayPose pose;
 V raw,angles;
 gooseneck::Quaternion orientation;
};

std::vector<Waypoint> planPasses(const Extracted& geometry,size_t selected,
                                 const gooseneck::Options& options,const Settings& settings){
 const auto& mode=settings.at("gooseneck.pass_mode");
 const bool dual=mode=="dual_groove";
 if(!dual && mode!="single" && mode!="split" && mode!="pass_a" && mode!="pass_b")
  throw std::invalid_argument("pass_mode must be single, split, dual_groove, pass_a or pass_b");
 std::vector<Waypoint> route;
 auto original=[&](size_t i,const std::string& pass,size_t groove){
  const auto& path=geometry.paths.at(groove-1);
  route.push_back({i,groove,pass,roles[i],gooseneck::displayPose(path,i),path.nominal[i],
                   options.offsets[i].angles,path.orientation[i]});
 };
 if(mode=="single"){
  for(size_t i=0;i<roles.size();++i) original(i,"single",selected);
  return route;
 }
 for(const std::string pass:{"pass_a","pass_b"}){
  if(!dual && mode!="split" && mode!=pass) continue;
  const size_t groove=dual && pass=="pass_b"?3-selected:selected;
  const auto& path=geometry.paths.at(groove-1);
  const auto start=route.size();
  const auto prefix="gooseneck."+pass;
  const auto& direction=settings.at(prefix+"_direction");
  if(direction!="forward" && direction!="reverse")
   throw std::invalid_argument(prefix+"_direction must be forward or reverse");
  const double distance=number(settings,prefix+"_clearance_mm");
  if(distance<=0 || distance>1000) throw std::invalid_argument(prefix+" clearance must be in (0,1000] mm");
  const auto weld=readOffset(settings,pass+"_weld_3");
  const auto safe=readOffset(settings,pass+"_safe_3");
  if(options.fixedWorkpieceX && (weld.angles.y || weld.angles.z || safe.angles.y || safe.angles.z))
   throw std::invalid_argument("固定交线X模式要求分段焊点及过渡点 pitch/yaw=0");
  const auto frame=gooseneck::applyAngles(path.thirdWeldFrame,weld.angles);
  const V body=frame[2]*(options.positiveBodyZ?1:-1);
  const V position=path.nominal[3]+weld.position;
  // A transition inherits its own corrected weld pose, then applies local rotation
  // and camera-axis translation. Travel reversal only changes sequence.
  const auto safeFrame=gooseneck::applyAngles(frame,safe.angles);
  const V retreat=body*distance;
  const V move=retreat+safe.position;
  if(move.dot(body)<=0) throw std::invalid_argument(pass+" 过渡点补偿抵消了沿枪体方向的退距");
  const auto corner=Waypoint{3,groove,pass,pass+"_weld_3",
   {position,body,frame[0],frame[1],frame[2],false},path.nominal[3],weld.angles,
   gooseneck::quaternion(frame[0],frame[1],frame[2])};
  const auto transition=Waypoint{3,groove,pass,pass+"_safe_3",
   {position+move,safeFrame[2]*(options.positiveBodyZ?1:-1),safeFrame[0],safeFrame[1],safeFrame[2],true},
   path.nominal[3]+retreat,safe.angles,gooseneck::quaternion(safeFrame[0],safeFrame[1],safeFrame[2])};
  if(pass=="pass_a"){
   for(size_t i=0;i<3;++i) original(i,pass,groove);
   route.push_back(corner);
   route.push_back(transition);
  }else{
   route.push_back(transition);
   route.push_back(corner);
   for(size_t i=4;i<8;++i) original(i,pass,groove);
  }
  if(direction=="reverse") std::reverse(route.begin()+start,route.end());
 }
 for(size_t i=1;i<route.size();++i){
  auto& q=route[i].orientation;
  const auto& prev=route[i-1].orientation;
  double dot=0;
  for(size_t j=0;j<4;++j) dot+=prev[j]*q[j];
  if(dot<0) for(double& component:q) component=-component;
 }
 return route;
}

void writeRows(const fs::path& target,const Extracted& g,
 const gooseneck::Options& o,const std::vector<Waypoint>& route){
 std::ofstream csv(target);csv.imbue(std::locale::classic());
 csv<<"order,x,y,z,qw,qx,qy,qz,raw_x,raw_y,raw_z,workpiece_x,workpiece_y,workpiece_z,"
 "raw_workpiece_x,raw_workpiece_y,raw_workpiece_z,pose_group,pose_source,weld_enabled,"
 "position_offset_group,applied_offset_workpiece_x,applied_offset_workpiece_y,applied_offset_workpiece_z,"
 "applied_offset_camera_x,applied_offset_camera_y,applied_offset_camera_z,roll,pitch,yaw,"
 "feature_type,point_source,groove,groove_order,world_tool_x_axis_x,world_tool_x_axis_y,world_tool_x_axis_z,"
 "world_torch_body_axis_x,world_torch_body_axis_y,world_torch_body_axis_z,tool_positive_z_direction,"
 "tool_x_reference,tool_x_workpiece_direction,body_tilt_deg,body_angle_to_base_deg,side_lean_deg,"
 "orientation_mode,joint_surface_count,side_normal_x,side_normal_y,side_normal_z,side_normal_source,"
 "joint_reference_normal_x,joint_reference_normal_y,joint_reference_normal_z,"
 "reference_intersection_x,reference_intersection_y,reference_intersection_z,tool_x_intersection_error_deg,pass_id,weld_number,pass_order\n"<<std::setprecision(12);
 const V x=gooseneck::unit(g.along),z=gooseneck::unit(g.up-x*g.up.dot(x)),y=z.cross(x);
 size_t passOrder=0,grooveOrder=0;
 for(size_t order=0;order<route.size();++order){
  const auto& point=route[order];
  const auto& p=g.paths.at(point.groove-1);
  if(order && route[order-1].groove!=point.groove)grooveOrder=0;
  if(order && route[order-1].pass!=point.pass) passOrder=0;
  const size_t i=point.source;
  const auto& pose=point.pose;
  const auto v=pose.position,raw=point.raw,offset=v-raw,a=point.angles;
  const V local=v-g.origin,rawLocal=raw-g.origin;
  csv<<order<<','<<v.x<<','<<v.y<<','<<v.z;
  for(double q:point.orientation)csv<<','<<q;
  csv<<','<<raw.x<<','<<raw.y<<','<<raw.z<<','<<local.dot(x)<<','<<local.dot(y)<<','<<local.dot(z)
   <<','<<rawLocal.dot(x)<<','<<rawLocal.dot(y)<<','<<rawLocal.dot(z)<<','<<point.role<<','
   <<(o.fixedWorkpieceX?"fixed_base_front_intersection":o.jointBisectors?"joint_normal_bisector":o.sideLeanDegrees!=0?"outward_side_lean_frame":o.bodyTiltDegrees!=0?"tilted_transverse_frame":"shared_transverse_frame")<<','
   <<(!pose.safe)<<','<<point.role<<','<<offset.dot(x)<<','<<offset.dot(y)<<','<<offset.dot(z)
   <<','<<offset.x<<','<<offset.y<<','<<offset.z<<','<<a.x<<','<<a.y<<','<<a.z
   <<','<<point.role<<','<<(pose.safe?"generated_safe_transition":"measured_red_seam_point")
   <<','<<point.groove<<','<<grooveOrder++<<','<<pose.toolX.x<<','<<pose.toolX.y<<','<<pose.toolX.z
   <<','<<pose.body.x<<','<<pose.body.y<<','<<pose.body.z
   <<','<<(o.positiveBodyZ?"tcp_to_body":"body_to_tcp")
   <<','<<(p.intersectionReference?"base_front_intersection":"gooseneck_transverse")<<','<<(o.positiveToolX?"positive_x":"negative_x")
   <<','<<o.bodyTiltDegrees<<','<<std::asin(std::clamp(pose.body.dot(gooseneck::unit(g.up)),-1.0,1.0))*180/std::acos(-1.0)
   <<','<<o.sideLeanDegrees<<','<<(o.fixedWorkpieceX?"fixed_workpiece_x":o.jointBisectors?"joint_bisector":"shared")<<','<<p.jointSurfaceCount[i]
   <<','<<p.sideNormal[i].x<<','<<p.sideNormal[i].y<<','<<p.sideNormal[i].z
   <<','<<(p.sideNormalMeasured[i]?"measured_side_plane":"reference_plane_fallback")
   <<','<<p.jointReferenceNormal[i].x<<','<<p.jointReferenceNormal[i].y<<','<<p.jointReferenceNormal[i].z
   <<','<<g.frontBaseIntersection.x<<','<<g.frontBaseIntersection.y<<','<<g.frontBaseIntersection.z
   <<','<<std::atan2(pose.toolX.cross(g.frontBaseIntersection*(o.positiveToolX?1:-1)).norm(),
      pose.toolX.dot(g.frontBaseIntersection*(o.positiveToolX?1:-1)))*180/std::acos(-1.0)
   <<','<<point.pass<<','<<(pose.safe?0:i)<<','<<passOrder++<<'\n';}
 csv.close();if(!csv)throw std::runtime_error("Cannot write normalized CSV");
}
void writeCloud(const fs::path& target,const pcl::PointCloud<pcl::PointXYZRGB>& points){
 std::ofstream out(target,std::ios::binary);
 out<<"ply\nformat binary_little_endian 1.0\nelement vertex "<<points.size()
 <<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
 for(const auto& p:points){const float xyz[3]={p.x,p.y,p.z};const unsigned char rgb[3]={p.r,p.g,p.b};
  out.write(reinterpret_cast<const char*>(xyz),sizeof(xyz));out.write(reinterpret_cast<const char*>(rgb),3);}
 out.close();if(!out)throw std::runtime_error("Cannot write result PLY");
}
}

const char* gooseneck_sdk::version(){return "1.4.0";}
gooseneck_sdk::RunResult gooseneck_sdk::run(const RunOptions& options){
 RunResult result;const auto start=std::chrono::steady_clock::now();
 try{
  if(options.output_prefix.empty()||fs::path(options.output_prefix).filename()!=options.output_prefix||
   options.output_prefix=="."||options.output_prefix=="..")throw std::invalid_argument("Output prefix must be a single filename");
  const auto s=load(options);const double height=number(s,"gooseneck.vertical_length_mm"),selected=number(s,"gooseneck.groove_index");
  if(height<1||height>10000||selected<1||selected>100||selected!=std::floor(selected))
   throw std::invalid_argument("Vertical length must be 1..10000 mm; groove_index must be an integer 1..100");
  gooseneck::Options o;o.clearance=number(s,"gooseneck.clearance_mm");
  const auto mode=s.at("gooseneck.orientation_mode");
  if(mode!="shared"&&mode!="joint_bisector"&&mode!="fixed_workpiece_x")
   throw std::invalid_argument("orientation_mode must be shared, joint_bisector or fixed_workpiece_x");
  o.jointBisectors=mode=="joint_bisector";
  o.fixedWorkpieceX=mode=="fixed_workpiece_x";
  if(o.clearance<=0||o.clearance>1000)throw std::invalid_argument("Clearance must be >0 and <=1000 mm");
  o.bodyTiltDegrees=number(s,"gooseneck.body_tilt_deg");
  if(std::abs(o.bodyTiltDegrees)>30)throw std::invalid_argument("Body tilt must be -30..30 degrees");
  o.sideLeanDegrees=number(s,"gooseneck.side_lean_deg");
  if(o.sideLeanDegrees<0||o.sideLeanDegrees>20)throw std::invalid_argument("Side lean must be 0..20 degrees");
  o.positiveToolX=boolean(s,"gooseneck.tool_x_positive");o.positiveBodyZ=boolean(s,"gooseneck.tool_z_to_body");
  const auto& passMode=s.at("gooseneck.pass_mode");
  for(size_t i=0;i<roles.size();++i){
   if((passMode!="single" && i==3) || (passMode=="pass_a" && i>3) ||
      (passMode=="pass_b" && i<3)) continue;
   o.offsets[i]=readOffset(s,roles[i]);
  }
  const fs::path directory=fs::absolute(options.output_directory);fs::create_directories(directory);
  Scratch temp(directory);const auto input=temp.path/"input.ply";stageInput(options.input_ply,input,s);
  const bool dual=passMode=="dual_groove";
  if(dual&&selected>2)throw std::invalid_argument("双槽模式的 A 段槽号只能是 1 或 2");
  const auto geometry=extract(input.string(),height,&o,dual?size_t(selected):0);
  const auto featureStart=std::chrono::steady_clock::now();
  if(size_t(selected)>geometry.paths.size())throw std::runtime_error("Requested groove_index exceeds detected groove count "+std::to_string(geometry.paths.size()));
  const auto route=planPasses(geometry,size_t(selected),o,s);
  std::vector<gooseneck::DisplayPose> poses;
  for(const auto& point:route){
   if(!std::isfinite(point.pose.position.norm())) throw std::runtime_error("Invalid waypoint");
   if(!poses.empty() && (point.pose.position-poses.back().position).norm()<0.5)
    throw std::runtime_error("相邻点间距小于 0.5 mm，请核对 "+point.role+" 及上一点的补偿与退距");
   poses.push_back(point.pose);
  }
  writeRows(temp.path/"features.csv",geometry,o,route);
  pcl::PointCloud<pcl::PointXYZRGB> cloud;
  if(pcl::io::loadPLYFile((temp.path/"input_colored.ply").string(),cloud)<0)throw std::runtime_error("Cannot read segmented preview");
  std::vector<gooseneck::PreviewPoint> markers;gooseneck::appendTrajectoryPreview(markers,poses);
  for(const auto& marker:markers){pcl::PointXYZRGB p;p.x=marker.position.x;p.y=marker.position.y;p.z=marker.position.z;
   p.r=marker.color[0];p.g=marker.color[1];p.b=marker.color[2];cloud.push_back(p);}
  writeCloud(temp.path/"result.ply",cloud);pcl::PointCloud<pcl::PointXYZRGB> points;
  for(const auto& pose:poses){const auto& v=pose.position;pcl::PointXYZRGB p;p.x=v.x;p.y=v.y;p.z=v.z;p.r=255;p.g=20;p.b=147;points.push_back(p);}
  writeCloud(temp.path/"feature_points.ply",points);
  std::ofstream meta(temp.path/"settings.conf");meta<<"# SDK "<<version()<<"; input="<<options.input_ply<<"; detected_grooves="<<geometry.paths.size()<<'\n';
  for(const auto& [k,v]:s)meta<<k<<'='<<v<<'\n';meta.close();if(!meta)throw std::runtime_error("Cannot save settings");
  for(const auto* suffix:{"result.ply","feature_points.ply","features.csv","settings.conf"})
   fs::rename(temp.path/suffix,directory/(options.output_prefix+"_"+suffix));
  result.csv_path=(directory/(options.output_prefix+"_features.csv")).string();
  result.visualization_ply_path=(directory/(options.output_prefix+"_result.ply")).string();
  result.feature_points_ply_path=(directory/(options.output_prefix+"_feature_points.ply")).string();
  result.seam_point_count=geometry.seamCount;result.path_point_count=route.size();
  result.feature_time_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-featureStart).count();
  result.status=0;result.message="ok";
  if(dual||passMode=="split"){
   result.message="A=P1..P5 B=P6..P11; P1/P5/P6/P11 transitions";
   if(dual){
    result.message+="; A groove="+std::to_string(route.front().groove)+", B groove="+std::to_string(route.back().groove);
    std::cout<<"WARNING: 双槽 "<<result.message<<"，P5 到 P6 跨槽，须复核整段净空。\n";
   }
   std::cout<<"WARNING: 鹅颈槽双段合并输出，P5/P6 为转场点。ABB 文本仅传位姿，请核对分段起熄弧逻辑。\n";
  }
  std::cout<<"Gooseneck SDK "<<version()<<": selected groove "<<int(selected)<<'/'<<geometry.paths.size()
   <<", "<<route.size()<<" points, mode="<<s.at("gooseneck.pass_mode")<<", tool +X="<<(o.positiveToolX?"+":"-")
   <<(o.fixedWorkpieceX?"green/yellow plane intersection":"transverse chord (projected when tilted)")
   <<", orientation="<<mode<<", body tilt="<<o.bodyTiltDegrees<<" deg, outward side lean="<<o.sideLeanDegrees
   <<" deg (no collision guarantee)"<<'\n';
  std::cout<<"绿色底板/黄色立面交线参考X（相机坐标，正向朝相机+X）="
   <<geometry.frontBaseIntersection.x<<','<<geometry.frontBaseIntersection.y<<','<<geometry.frontBaseIntersection.z
   <<"；工具+Z="<<(o.positiveBodyZ?"TCP->枪体":"枪体->TCP")<<'\n';
  for(size_t i=0;i<route.size();++i){
   const auto& pose=route[i].pose;
   std::cout<<"P"<<i+1<<" "<<route[i].pass<<" 槽"<<route[i].groove<<" "<<route[i].role
    <<" 工具X="<<pose.toolX.x<<','<<pose.toolX.y<<','<<pose.toolX.z
    <<" 工具Z="<<pose.toolZ.x<<','<<pose.toolZ.y<<','<<pose.toolZ.z<<'\n';
  }
 }catch(const std::exception& e){result.message=e.what();}
 result.total_time_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
 result.primary_time_ms=result.total_time_ms-result.feature_time_ms;return result;
}
