// Copyright 2023, IRVS Laboratory, Kyushu University, Japan.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef BLACKBOARD_TEMPLATE_HPP
#define BLACKBOARD_TEMPLATE_HPP

#include <regex>
#include <stdexcept>
#include <string>

#include "behaviortree_cpp_v3/blackboard.h"

//---------------------------------------------
// 文字列中の \key\ を Blackboard の値で置換する
//
// 例: Blackboard に dump_name = "mst2200vdr" がある場合
//   "SAMPLE_BLACKBOARD_\dump_name\"  -> "SAMPLE_BLACKBOARD_mst2200vdr"
//   "\CURRENT_SECTION\"              -> "Section4"
//
// \...\ を含まない文字列はそのまま返す。
// 対応型: std::string / int / int64_t / double / bool
// キーが見つからない場合は std::runtime_error を投げる。
//---------------------------------------------
inline std::string expandBlackboardTemplate(
    const std::string& src,
    const BT::Blackboard::Ptr& bb)
{
    static const std::regex ref_re(R"(\\([A-Za-z0-9_]+)\\)");

    std::string out;
    auto begin = std::sregex_iterator(src.begin(), src.end(), ref_re);
    auto end = std::sregex_iterator();
    size_t last = 0;

    for (auto it = begin; it != end; ++it)
    {
        const auto& m = *it;
        out.append(src, last, m.position() - last);

        const std::string key = m[1].str();
        const BT::Any* any = bb->getAny(key);

        if (!any || any->empty())
        {
            throw std::runtime_error("Blackboard key not found: " + key);
        }

        if (any->type() == typeid(std::string))
            out += any->cast<std::string>();
        else if (any->type() == typeid(int))
            out += std::to_string(any->cast<int>());
        else if (any->type() == typeid(int64_t))
            out += std::to_string(any->cast<int64_t>());
        else if (any->type() == typeid(double))
            out += std::to_string(any->cast<double>());
        else if (any->type() == typeid(bool))
            out += any->cast<bool>() ? "true" : "false";
        else
            throw std::runtime_error("Unsupported Blackboard type: " + key);

        last = m.position() + m.length();
    }

    out.append(src, last, std::string::npos);
    return out;
}

#endif
