// Copyright 2023, IRVS Laboratory, Kyushu University, Japan.

#ifndef MONGO_ARRAY_WRITER_HPP
#define MONGO_ARRAY_WRITER_HPP

#include "rclcpp/rclcpp.hpp"
#include <thread>
#include <iostream>

#include <bsoncxx/types.hpp>
#include <bsoncxx/builder/stream/document.hpp>
#include <bsoncxx/builder/basic/array.hpp>

#include <mongocxx/client.hpp>
#include <mongocxx/pool.hpp>
#include <mongocxx/uri.hpp>

#include "behaviortree_cpp_v3/action_node.h"
#include "tms_ts_primitive/common/blackboard_template.hpp"

using namespace BT;
using bsoncxx::builder::stream::open_document;
using bsoncxx::builder::stream::close_document;

class MongoArrayWriter : public SyncActionNode
{
public:

    MongoArrayWriter(const std::string& name,
                     const NodeConfiguration& config)
        : SyncActionNode(name, config),
          pool_(mongocxx::uri{})
    {
    }

    static PortsList providedPorts()
    {
        return{
            // "*" を指定すると、<param> に input_value を含む全レコードが対象 (operation="remove" のみ)
            InputPort<std::string>("mongo_record_name"),
            InputPort<std::string>("mongo_param_name"),
            InputPort<std::string>("input_value"),
            InputPort<std::string>("operation"),    // add(Duplicates are not included) / push (Duplicates included)/ remove (delete designated one) / reset (delete all in array) / unset (delete the key itself; input_value not required)
            // (optional) 指定すると <mongo_param_name>.<search_key> の配列を操作する
            //   例: mongo_param_name="passing_dump", search_key="Section4"
            //       -> passing_dump.Section4 の配列が対象
            InputPort<std::string>("search_key")
        };
    }

    NodeStatus tick() override
    {
        auto record = getInput<std::string>("mongo_record_name");
        auto param  = getInput<std::string>("mongo_param_name");
        auto value  = getInput<std::string>("input_value");
        auto op     = getInput<std::string>("operation");

        if(!record || !param || !op)
            return NodeStatus::FAILURE;

        // reset / unset 以外は input_value 必須
        if(!value && op.value()!="reset" && op.value()!="unset")
            return NodeStatus::FAILURE;

        //---------------------------------------------
        // record_name / search_key の \key\ を Blackboard 値で置換
        //---------------------------------------------
        std::string record_name;
        std::string param_name = param.value();
        try
        {
            record_name = expandBlackboardTemplate(record.value(), config().blackboard);

            auto search_key = getInput<std::string>("search_key");
            if(search_key && !search_key.value().empty())
            {
                param_name += "." + expandBlackboardTemplate(search_key.value(), config().blackboard);
            }
        }
        catch(const std::exception& e)
        {
            std::cout<<"[MongoArrayWriter] "<<e.what()<<std::endl;
            return NodeStatus::FAILURE;
        }

        //---------------------------------------------
        // Mongo
        //---------------------------------------------
        auto client = pool_.acquire();

        auto db = (*client)["rostmsdb"];
        auto collection = db["parameter"];

        // "*" : 全レコード対象 (remove のみ許可)
        const bool all_records = (record_name == "*");
        if(all_records && op.value()!="remove")
        {
            std::cout<<"[MongoArrayWriter] mongo_record_name=\"*\" is only allowed with operation=\"remove\""<<std::endl;
            return NodeStatus::FAILURE;
        }

        bsoncxx::builder::stream::document filter;
        if(!all_records)
            filter << "record_name" << record_name;

        //---------------------------------------------
        // value
        //---------------------------------------------

        bsoncxx::types::bson_value::value bson_value("");

        std::string v = value ? value.value() : "";

        // Blackboard
        if(!v.empty() && v.front()=='\\' && v.back()=='\\')
        {
            std::string bb_key = v.substr(1,v.size()-2);

            auto bb = config().blackboard;

            bool b;
            int i;
            double d;
            std::string s;

            if(bb->get(bb_key,s))
            {
                if(s=="true" || s=="false")
                    bson_value = bsoncxx::types::b_bool{s=="true"};
                else
                    bson_value = bsoncxx::types::b_utf8{s};
            }
            else if(bb->get(bb_key,b))
            {
                bson_value = bsoncxx::types::b_bool{b};
            }
            else if(bb->get(bb_key,i))
            {
                bson_value = bsoncxx::types::b_int32{i};
            }
            else if(bb->get(bb_key,d))
            {
                bson_value = bsoncxx::types::b_double{d};
            }
            else
            {
                std::cout<<"Unsupported Blackboard type"<<std::endl;
                return NodeStatus::FAILURE;
            }
        }

        // Literal
        else
        {
            if(v.size()>=2 && v.front()=='"' && v.back()=='"')
            {
                bson_value = bsoncxx::types::b_utf8{
                    v.substr(1,v.size()-2)};
            }
            else if(v=="true" || v=="false")
            {
                bson_value = bsoncxx::types::b_bool{v=="true"};
            }
            else
            {
                try{
                    int i=std::stoi(v);
                    bson_value=bsoncxx::types::b_int32{i};
                }
                catch(...)
                {
                    try{
                        double d=std::stod(v);
                        bson_value=bsoncxx::types::b_double{d};
                    }
                    catch(...)
                    {
                        bson_value=bsoncxx::types::b_utf8{v};
                    }
                }
            }
        }

        //---------------------------------------------
        // update
        //---------------------------------------------
        bsoncxx::builder::stream::document update;

        if(op.value()=="add")
        {
            update << "$addToSet"
                   << open_document
                   << param_name
                   << bson_value
                   << close_document;
        }
        else if(op.value()=="push")
        {
            update << "$push"
                   << open_document
                   << param_name
                   << bson_value
                   << close_document;
        }
        else if(op.value()=="remove")
        {
            update << "$pull"
                   << open_document
                   << param_name
                   << bson_value
                   << close_document;
        }
        else if(op.value()=="reset")
        {
            // 空の配列 []
            bsoncxx::builder::basic::array empty_array;

            update << "$set"
                   << open_document
                   << param_name
                   << bsoncxx::types::b_array{empty_array.extract()}
                   << close_document;
        }
        else if(op.value()=="unset")
        {
            // キー自体を削除 (例: passing_dump.Section4 を消す)
            // 存在しないキーを指定してもエラーにはならない
            update << "$unset"
                   << open_document
                   << param_name
                   << ""
                   << close_document;
        }
        else
        {
            std::cout<<"Unknown operation : "<<op.value()<<std::endl;
            return NodeStatus::FAILURE;
        }

        update
            << "$currentDate"
            << open_document
            << "timestamps"
            << true
            << close_document;

        try
        {
            if(all_records)
            {
                // <param> に値を含むレコードすべてから $pull
                // 該当レコードが無くても SUCCESS
                filter << param_name << bson_value;
                collection.update_many(filter.view(), update.view());
                return NodeStatus::SUCCESS;
            }

            auto result =
                collection.update_one(filter.view(),
                                      update.view());

            if(result && result->matched_count()>0)
                return NodeStatus::SUCCESS;
        }
        catch(const std::exception& e)
        {
            std::cout<<e.what()<<std::endl;
        }

        return NodeStatus::FAILURE;
    }

private:

    mongocxx::pool pool_;
};

#endif