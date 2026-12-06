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

#ifndef MONGO_DICT_ARRAY_READER_HPP
#define MONGO_DICT_ARRAY_READER_HPP

#include <iostream>
#include <string>
#include <vector>

#include <bsoncxx/types.hpp>
#include <bsoncxx/json.hpp>
#include <bsoncxx/builder/stream/document.hpp>

#include <mongocxx/client.hpp>
#include <mongocxx/pool.hpp>
#include <mongocxx/uri.hpp>

#include "behaviortree_cpp_v3/action_node.h"
#include "tms_ts_primitive/common/blackboard_template.hpp"

using namespace BT;

//---------------------------------------------
// MongoDictArrayReader
//
// record_name で指定したドキュメントの
//   <mongo_param_name> : { <search_key> : [ ... ], ... }
// という「辞書の中の配列」を読み出すノード。
//
// 例: mongo_param_name="passing_dump", search_key="Section4"
//   "passing_dump": { "Section4": ["mst2200vdr"] }
//   -> output_type="array" : ["mst2200vdr"] (std::vector<std::string>)
//   -> output_type="len"   : 1 (int)
//   -> output_type="[0]"   : "mst2200vdr" (std::string)
//
// 戻り値:
//   SUCCESS : search_key が含まれており、値が配列 ([] も含む)
//   FAILURE : search_key が含まれていない / 配列でない / その他エラー
//
// mongo_record_name, search_key では \key\ による
// Blackboard 参照 (部分置換も可) が使える。
//   例: search_key="\CURRENT_SECTION\"
//---------------------------------------------
class MongoDictArrayReader : public SyncActionNode
{
public:
    MongoDictArrayReader(
        const std::string& name,
        const NodeConfiguration& config)
        : SyncActionNode(name, config),
          pool_(mongocxx::uri{})
    {
    }

    static PortsList providedPorts()
    {
        return
        {
            InputPort<std::string>("output_port"),
            InputPort<std::string>("mongo_record_name"),
            InputPort<std::string>("mongo_param_name"),
            InputPort<std::string>("search_key"),

            // "array" : array全体
            // "len"   : arrayの長さ
            // "[n]" / "n"   : n番目の要素
            // "[-n]" / "-n" : 後ろからn番目の要素
            InputPort<std::string>("output_type")
        };
    }

    NodeStatus tick() override
    {
        auto output_port = getInput<std::string>("output_port");
        auto record_in   = getInput<std::string>("mongo_record_name");
        auto param_name  = getInput<std::string>("mongo_param_name");
        auto key_in      = getInput<std::string>("search_key");
        auto output_type = getInput<std::string>("output_type");

        if (!output_port || !record_in || !param_name || !key_in || !output_type)
        {
            log() << "missing required input." << std::endl;
            return NodeStatus::FAILURE;
        }

        try
        {
            const std::string record_name =
                expandBlackboardTemplate(record_in.value(), config().blackboard);
            const std::string search_key =
                expandBlackboardTemplate(key_in.value(), config().blackboard);

            //---------------------------------------------
            // MongoDB
            //---------------------------------------------
            auto client = pool_.acquire();
            auto collection = (*client)["rostmsdb"]["parameter"];

            bsoncxx::builder::stream::document filter;
            filter << "record_name" << record_name;

            auto doc = collection.find_one(filter.view());
            if (!doc)
            {
                log() << "Couldn't find record_name [" << record_name
                      << "] in parameter collection" << std::endl;
                return NodeStatus::FAILURE;
            }

            //---------------------------------------------
            // <param_name> (dict)
            //---------------------------------------------
            auto dict = doc->view()[param_name.value()];
            if (!dict)
            {
                log() << "Parameter [" << param_name.value()
                      << "] was not found." << std::endl;
                return NodeStatus::FAILURE;
            }
            if (dict.type() != bsoncxx::type::k_document)
            {
                log() << "Parameter [" << param_name.value()
                      << "] is not a document. BSON type: "
                      << bsoncxx::to_string(dict.type()) << std::endl;
                return NodeStatus::FAILURE;
            }

            //---------------------------------------------
            // <param_name>.<search_key> (array)
            //---------------------------------------------
            auto element = dict.get_document().value[search_key];
            if (!element)
            {
                log() << "[" << param_name.value() << "] does not contain ["
                      << search_key << "]" << std::endl;
                return NodeStatus::FAILURE;
            }
            if (element.type() != bsoncxx::type::k_array)
            {
                log() << "[" << param_name.value() << "." << search_key
                      << "] is not an array. BSON type: "
                      << bsoncxx::to_string(element.type()) << std::endl;
                return NodeStatus::FAILURE;
            }

            std::vector<std::string> values;
            for (auto&& v : element.get_array().value)
            {
                switch (v.type())
                {
                    case bsoncxx::type::k_utf8:
                        values.push_back(v.get_utf8().value.to_string());
                        break;
                    case bsoncxx::type::k_int32:
                        values.push_back(std::to_string(v.get_int32().value));
                        break;
                    case bsoncxx::type::k_int64:
                        values.push_back(std::to_string(v.get_int64().value));
                        break;
                    case bsoncxx::type::k_double:
                        values.push_back(std::to_string(v.get_double().value));
                        break;
                    case bsoncxx::type::k_bool:
                        values.push_back(v.get_bool().value ? "true" : "false");
                        break;
                    default:
                        log() << "Unsupported BSON type in array: "
                              << bsoncxx::to_string(v.type()) << std::endl;
                        return NodeStatus::FAILURE;
                }
            }

            return storeOutput(output_port.value(), output_type.value(), values);
        }
        catch (const std::exception& e)
        {
            log() << "Exception caught: " << e.what() << std::endl;
            return NodeStatus::FAILURE;
        }
    }

private:
    std::ostream& log() const
    {
        return std::cout << "[MongoDictArrayReader] ";
    }

    NodeStatus storeOutput(
        const std::string& output_port,
        std::string type,
        const std::vector<std::string>& values)
    {
        // "0" や "[0]" のように " で囲まれた値も受け付ける
        if (type.size() >= 2 && type.front() == '"' && type.back() == '"')
        {
            type = type.substr(1, type.size() - 2);
        }

        if (type == "array")
        {
            config().blackboard->set(output_port, values);
            log() << "Stored array [" << output_port << "] : [";
            for (size_t i = 0; i < values.size(); ++i)
            {
                std::cout << values[i] << (i + 1 < values.size() ? ", " : "");
            }
            std::cout << "]" << std::endl;
            return NodeStatus::SUCCESS;
        }

        if (type == "len")
        {
            const int length = static_cast<int>(values.size());
            config().blackboard->set(output_port, length);
            log() << "Stored array length [" << output_port << "] : "
                  << length << std::endl;
            return NodeStatus::SUCCESS;
        }

        // [n] / [-n] / n / -n
        std::string index_string = type;
        if (type.size() >= 3 && type.front() == '[' && type.back() == ']')
        {
            index_string = type.substr(1, type.size() - 2);
        }

        int index = 0;
        try
        {
            size_t pos = 0;
            index = std::stoi(index_string, &pos);
            if (pos != index_string.size())
            {
                throw std::invalid_argument("invalid index");
            }
        }
        catch (const std::exception&)
        {
            log() << "Unknown output_type: " << type
                  << " (supported: \"array\", \"len\", \"[n]\", \"[-n]\", \"n\", \"-n\")"
                  << std::endl;
            return NodeStatus::FAILURE;
        }

        if (index < 0)
        {
            index += static_cast<int>(values.size());
        }
        if (index < 0 || index >= static_cast<int>(values.size()))
        {
            log() << "Array index out of range: " << type
                  << " (array size = " << values.size() << ")" << std::endl;
            return NodeStatus::FAILURE;
        }

        config().blackboard->set(output_port, values[index]);
        log() << "Stored array element [" << output_port << "] : "
              << values[index] << " (index = " << index << ")" << std::endl;
        return NodeStatus::SUCCESS;
    }

    mongocxx::pool pool_;
};

#endif
