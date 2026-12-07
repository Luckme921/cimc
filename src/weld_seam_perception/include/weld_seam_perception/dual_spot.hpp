#pragma once

#include <weld_seam_sdk/weld_seam_sdk.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace dual_spot {
inline std::vector<std::string> fields(const std::string& row) {
    std::istringstream stream(row);
    std::vector<std::string> result;
    std::string value;
    while (std::getline(stream, value, ',')) result.push_back(value);
    return result;
}

inline double number(const std::string& text) {
    size_t used = 0;
    double value = std::stod(text, &used);
    if (used != text.size() || std::isnan(value)) throw std::invalid_argument("无效数值 " + text);
    return value;
}

struct Region { std::string name; std::vector<std::string> overrides; std::array<double,6> bounds; };

inline std::vector<Region> parse(const std::vector<std::string>& records) {
    if (records.empty()) return {};
    if (records.size() != 2) throw std::invalid_argument("双 ROI 需要两个区域");
    std::vector<Region> result;
    const char* keys[] = {"min_x","max_x","min_y","max_y","min_z","max_z"};
    for (const auto& line : records) {
        auto parts = fields(line);
        if (parts.size()!=7 || !std::regex_match(parts[0],std::regex("[A-Za-z][A-Za-z0-9_-]{0,31}")))
            throw std::invalid_argument("无效的双 ROI 配置");
        Region region{parts[0], {"roi.enable=true"}, {}};
        for (size_t i=0;i<6;++i) {
            region.bounds[i]=number(parts[i+1]);
            if (i%2 && !(region.bounds[i-1]<region.bounds[i])) throw std::invalid_argument("ROI 边界反向或为空");
            region.overrides.push_back(std::string("roi.")+keys[i]+"="+parts[i+1]);
        }
        result.push_back(region);
    }
    if (result[0].name==result[1].name) throw std::invalid_argument("区域名重复");
    for(size_t i=0;i<6;i+=2)
        if(result[0].bounds[i+1]<result[1].bounds[i] || result[1].bounds[i+1]<result[0].bounds[i]) return result;
    throw std::invalid_argument("两区域应分开，不能重叠或接触");
}

// CSVs emitted by this SDK have unquoted scalar fields. Validate both complete
// paths before exposing one combined CSV to the ROS publisher.
inline weld_seam_sdk::RunResult run(weld_seam_sdk::RunOptions options,
                                    const std::vector<Region>& regions, size_t limit) {
    using Clock = std::chrono::steady_clock;
    auto start = Clock::now();
    weld_seam_sdk::RunResult result;
    const auto prefix=options.output_prefix;
    auto base=options.parameter_overrides;
    base.erase(std::remove_if(base.begin(), base.end(), [](const auto& s){return s.rfind("roi.",0)==0;}),base.end());
    std::string common_header;
    std::ostringstream combined, summary;
    size_t count=0;
    try {
        for (const auto& region : regions) {
            options.output_prefix = prefix+"_region_"+region.name;
            options.parameter_overrides = base;
            options.parameter_overrides.insert(options.parameter_overrides.end(),region.overrides.begin(),region.overrides.end());
            const auto part=weld_seam_sdk::run(options);
            if(part.status!=0) throw std::runtime_error(region.name+" 提取失败: "+part.message);
            if(part.path_point_count<3 || part.path_point_count>limit-count)
                throw std::runtime_error(region.name+" 点数不足或合计超过 ABB 上限");
            std::ifstream stream(part.csv_path);
            std::string header, line;
            if(!std::getline(stream,header)) throw std::runtime_error("缺少区域 CSV");
            if(common_header.empty()) {common_header=header; combined<<header<<",roi_region\n";}
            if(common_header!=header) throw std::runtime_error("分区 CSV 表头不一致");
            const auto names=fields(header);
            std::map<std::string,size_t> index;
            for(size_t i=0;i<names.size();++i) index[names[i]]=i;
            if(names.empty() || names.front()!="order") throw std::runtime_error("缺少点序");
            size_t n=0;
            while(std::getline(stream,line)) {
                const auto values=fields(line);
                const auto get=[&](const char* key){return values.at(index.at(key));};
                if(n>=part.path_point_count || get("order")!=std::to_string(n)) throw std::runtime_error("点序无效");
                const bool first=n==0, last=n+1==part.path_point_count;
                auto type=get("feature_type");
                if ((first && type!="start_transition") || (last && type!="end_transition") ||
                    (!first && !last && type!="straight_left_waist_midpoint" && type!="straight_right_waist_midpoint") ||
                    get("weld_enabled")!=(first||last?"0":"1")) throw std::runtime_error("点焊轨迹角色不匹配");
                double norm=0;
                for(const auto key:{"x","y","z","qw","qx","qy","qz"}) {
                    auto v=number(get(key));
                    if(!std::isfinite(v)) throw std::runtime_error("非有限位姿");
                    if(key[0]=='q') norm+=v*v;
                }
                if(std::abs(norm-1.0)>0.002) throw std::runtime_error("无效的四元数");
                combined<<count++<<line.substr(line.find(','))<<','<<region.name<<'\n';
                ++n;
            }
            if(stream.bad() || n!=part.path_point_count) throw std::runtime_error("区域 CSV 读取失败或点数不符");
            summary<<region.name<<"=P"<<(count-n+1)<<"..P"<<count<<" ";
            result.normal_time_ms+=part.normal_time_ms;
            result.primary_time_ms+=part.primary_time_ms;
            result.feature_time_ms+=part.feature_time_ms;
            result.seam_point_count+=part.seam_point_count;
        }
        const auto path=std::filesystem::path(options.output_directory)/(prefix+"_dual_features.csv");
        std::ofstream file(path.string()+".tmp");
        file<<combined.str();
        file.close();
        if(!file) throw std::runtime_error("无法保存双 ROI CSV");
        std::filesystem::rename(path.string()+".tmp",path);
        result.csv_path=path.string();
        result.path_point_count=count;
        result.status=0;
        result.message=summary.str();
    } catch(const std::exception& error) {
        result.status=-1;
        result.message=error.what();
    }
    result.total_time_ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    return result;
}
}  // namespace dual_spot
