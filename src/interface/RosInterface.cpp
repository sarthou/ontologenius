#include "ontologenius/interface/RosInterface.h"

#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "ontologenius/compat/ros.h"
#include "ontologenius/core/ontoGraphs/Ontology.h"
#include "ontologenius/core/reasoner/plugins/ReasonerInterface.h"
#include "ontologenius/core/subscription/SubscriptionManager.h"
#include "ontologenius/core/utility/error_code.h"
#include "ontologenius/graphical/Display.h"
#include "ontologenius/interface/InterfaceParams.h"
#include "ontologenius/utils/String.h"

#define PUB_QUEU_SIZE 1000
#define SUB_QUEU_SIZE 10000

namespace ontologenius {

  RosInterface::RosInterface(const std::string& name) : onto_(new Ontology()),
                                                        reasoners_(name),
                                                        subscriber_(name),
                                                        feeder_echo_(getTopicName("insert_echo", name), getTopicName("insert_explanations", name)),
#ifdef ONTO_TEST
                                                        end_feed_(true),
#endif
                                                        name_(name),
                                                        run_(true),
                                                        feeder_rate_(FEEDER_DEFAULT_RATE),
                                                        feeder_end_pub_(getTopicName("end", name), PUB_QUEU_SIZE),
                                                        display_(true)
  {
    onto_->setDisplay(display_);
    onto_->setInstanceName(name_);
    reasoners_.link(onto_);
    feeder_.link(onto_);
    subscriber_.link(onto_);
    sparql_.link(onto_);
  }

  RosInterface::RosInterface(RosInterface& other, const std::string& name) : onto_(new Ontology(*other.onto_)),
                                                                             reasoners_(name),
                                                                             subscriber_(name),
                                                                             feeder_echo_(getTopicName("insert_echo", name), getTopicName("insert_explanations", name)),
#ifdef ONTO_TEST
                                                                             end_feed_(true),
#endif
                                                                             name_(name),
                                                                             run_(true),
                                                                             feeder_rate_(FEEDER_COPY_RATE),
                                                                             feeder_end_pub_(getTopicName("end", name), PUB_QUEU_SIZE),
                                                                             display_(true)
  {
    other.lock();
    onto_->setDisplay(display_);
    onto_->setInstanceName(name_);
    other.release();

    reasoners_.link(onto_);
    feeder_.link(onto_);
    feeder_.setVersioning(true);
    subscriber_.link(onto_);
    sparql_.link(onto_);
  }

  RosInterface::~RosInterface()
  {
    lock();
    delete onto_;
  }

  void RosInterface::init(const std::string& lang, const std::string& intern_file,
                          const std::vector<std::string>& files, const std::string& config_path,
                          size_t feeder_rate)
  {
    feeder_rate_ = feeder_rate;

    onto_->setLanguage(lang);
    std::string dedicated_intern_file = intern_file;
    if(name_.empty() == false)
    {
      const size_t pose = dedicated_intern_file.find(".owl");
      if(pose != std::string::npos)
        dedicated_intern_file.insert(pose, "_" + name_);
    }
    intern_file_ = dedicated_intern_file;

    files_ = files;
    if(onto_->preload(dedicated_intern_file) == false)
      for(const auto& file : files)
        onto_->readFromFile(file);

    reasoners_.configure(config_path);
    reasoners_.load();
    Display::info("Plugins loaded : " + reasoners_.list());
  }

  void RosInterface::init(const std::string& lang, const std::string& config_path)
  {
    onto_->setLanguage(lang);

    reasoners_.configure(config_path);
    reasoners_.load();
    Display::info("Plugins loaded : " + reasoners_.list());

    feeder_.activateVersionning(true);
  }

  void RosInterface::run()
  {
    auto sub_insert = compat::onto_ros::Subscriber<std_msgs_compat::String>(
      getTopicName("insert"),
      PUB_QUEU_SIZE,
      &RosInterface::knowledgeCallback,
      this);
    (void)sub_insert;

    auto sub_insert_stamped = compat::onto_ros::Subscriber<compat::OntologeniusStampedString>(
      getTopicName("insert_stamped"),
      PUB_QUEU_SIZE,
      &RosInterface::stampedKnowledgeCallback,
      this);
    (void)sub_insert_stamped;

    std::vector<compat::onto_ros::Service<compat::OntologeniusService>> str_services;
    str_services.emplace_back(getTopicName("actions"), &RosInterface::actionsHandle, this);
    str_services.emplace_back(getTopicName("reasoner"), &RosInterface::reasonerHandle, this);
    str_services.emplace_back(getTopicName("feeder"), &RosInterface::feederHandle, this);

    str_services.emplace_back(getTopicName("class"), &RosInterface::classHandle, this);
    str_services.emplace_back(getTopicName("object_property"), &RosInterface::objectPropertyHandle, this);
    str_services.emplace_back(getTopicName("data_property"), &RosInterface::dataPropertyHandle, this);
    str_services.emplace_back(getTopicName("individual"), &RosInterface::individualHandle, this);

    std::vector<compat::onto_ros::Service<compat::OntologeniusIndexService>> idx_services;
    idx_services.emplace_back(getTopicName("class_index"), &RosInterface::classIndexHandle, this);
    idx_services.emplace_back(getTopicName("object_property_index"), &RosInterface::objectPropertyIndexHandle, this);
    idx_services.emplace_back(getTopicName("data_property_index"), &RosInterface::dataPropertyIndexHandle, this);
    idx_services.emplace_back(getTopicName("individual_index"), &RosInterface::individualIndexHandle, this);

    const compat::onto_ros::Service<compat::OntologeniusConversion> srv_conversion(
      getTopicName("conversion"), &RosInterface::conversionHandle, this);
    (void)srv_conversion;

    auto srv_sparql = compat::onto_ros::Service<compat::OntologeniusSparqlService>(
      getTopicName("sparql"), &RosInterface::sparqlHandle, this);
    (void)srv_sparql;

    auto srv_sparql_idx = compat::onto_ros::Service<compat::OntologeniusSparqlIndexService>(
      getTopicName("sparql_index"), &RosInterface::sparqlIndexHandle, this);
    (void)srv_sparql_idx;

    std::thread feed_thread(&RosInterface::feedThread, this);
    std::thread periodic_reasoning_thread(&RosInterface::periodicReasoning, this);
    std::thread subscription_thread(&SubscriptionManager::run, &subscriber_);

    if(name_.empty() == false)
      Display::info(name_ + " is ready");
    else
      Display::info("Ontologenius is ready");

    periodic_reasoning_thread.join();
    feed_thread.join();
    subscriber_.stop();
    subscription_thread.join();
  }

  void RosInterface::stop()
  {
    run_ = false;
  }

  void RosInterface::lock()
  {
    feeder_mutex_.lock();
    reasoner_mutex_.lock();
  }

  void RosInterface::release()
  {
    reasoner_mutex_.unlock();
    feeder_mutex_.unlock();
  }

  bool RosInterface::close()
  {
    if(onto_->close() == false)
      return false;
    reasoners_.initialize();
    reasoners_.runPostReasoners();

    reasoner_mutex_.lock();
    reasoners_.getExplanations(); // flush explanations of initialization
    reasoner_mutex_.unlock();

    return true;
  }

  void RosInterface::setDisplay(bool display)
  {
    display_ = display;
    onto_->setDisplay(display_);
  }

  /***************
   *
   * Callbacks
   *
   ****************/

  void RosInterface::knowledgeCallback(const compat::onto_ros::MessageWrapper<std_msgs_compat::String>& msg)
  {
    auto now = compat::onto_ros::Node::get().currentTime();

    feeder_.store(msg->data, {(uint32_t)now.seconds(), (uint32_t)now.nanoseconds()});
  }

  void RosInterface::stampedKnowledgeCallback(const compat::onto_ros::MessageWrapper<compat::OntologeniusStampedString>& msg)
  {
    feeder_.store(msg->data, {msg->stamp.seconds, msg->stamp.nanoseconds});
  }

  bool RosInterface::actionsHandle(compat::onto_ros::ServiceWrapper<compat::OntologeniusService::Request>& req,
                                   compat::onto_ros::ServiceWrapper<compat::OntologeniusService::Response>& res)
  {
    return [this](auto&& req, auto&& res) {
      res->code = 0;

      removeUselessSpace(req->action);
      removeUselessSpace(req->param);

      switch(hashStr(req->action))
      {
      case "add"_act:
        res->code = onto_->readFromUri(req->param);
        break;
      case "fadd"_act:
        res->code = onto_->readFromFile(req->param);
        break;
      case "save"_act:
      {
        // param is of the form: path[|namespace or split]
        const size_t sep = req->param.find('|');
        if(sep == std::string::npos)
          onto_->save(req->param);
        else
          onto_->save(req->param.substr(0, sep), req->param.substr(sep + 1));
        break;
      }
      case "export"_act:
        feeder_.exportToXml(req->param);
        break;
      case "close"_act:
        if(close() == false)
          res->code = REQUEST_ERROR;
        break;
      case "reset"_act:
      {
        lock();
        delete onto_;
        onto_ = new Ontology();
        onto_->setDisplay(display_);
        onto_->setInstanceName(name_);
        reasoners_.link(onto_);
        feeder_.link(onto_);
        subscriber_.link(onto_);
        sparql_.link(onto_);

        if(onto_->preload(intern_file_) == false)
          for(auto& file : files_)
            onto_->readFromFile(file);
        release();
        break;
      }
      case "clear"_act:
      {
        lock();
        delete onto_;
        onto_ = new Ontology();
        onto_->setDisplay(display_);
        onto_->setInstanceName(name_);
        reasoners_.link(onto_);
        feeder_.link(onto_);
        subscriber_.link(onto_);
        sparql_.link(onto_);
        release();
        break;
      }
      case "setLang"_act:
        onto_->setLanguage(req->param);
        break;
      case "getLang"_act:
        res->values.push_back(onto_->getLanguage());
        break;
      default:
        res->code = UNKNOW_ACTION;
      }

      return true;
    }(compat::onto_ros::getServicePointer(req), compat::onto_ros::getServicePointer(res));
  }

  bool RosInterface::reasonerHandle(compat::onto_ros::ServiceWrapper<compat::OntologeniusService::Request>& req,
                                    compat::onto_ros::ServiceWrapper<compat::OntologeniusService::Response>& res)
  {
    return [this](auto&& req, auto&& res) {
      res->code = 0;

      reasoner_mutex_.lock();
      switch(hashStr(req->action))
      {
      case "activate"_act:
        res->code = reasoners_.activate(req->param);
        break;
      case "deactivate"_act:
        res->code = reasoners_.deactivate(req->param);
        break;
      case "list"_act:
        res->values = reasoners_.listVector();
        break;
      case "activeList"_act:
        res->values = reasoners_.activeListVector();
        break;
      case "getDescription"_act:
        res->values.push_back(reasoners_.getDescription(req->param));
        break;
      default:
        res->code = UNKNOW_ACTION;
      }
      reasoner_mutex_.unlock();

      return true;
    }(compat::onto_ros::getServicePointer(req), compat::onto_ros::getServicePointer(res));
  }

  bool RosInterface::feederHandle(compat::onto_ros::ServiceWrapper<compat::OntologeniusService::Request>& req,
                                  compat::onto_ros::ServiceWrapper<compat::OntologeniusService::Response>& res)
  {
    return [this](auto&& req, auto&& res) {
      res->code = 0;

      removeUselessSpace(req->action);
      InterfaceParams params;
      params.extractStringParams(req->param);

      switch(hashStr(req->action))
      {
      case "export"_act:
        feeder_.exportToXml(params());
        break;
      case "compare"_act:
        if(feeder_.areSameStates(params(), params.selector))
          res->values.push_back("true");
        else
          res->values.push_back("false");
        break;
      case "currentCommit"_act:
        res->values.push_back(feeder_.getCurrentCommit());
        break;
      case "nbUncommitData"_act:
        res->values.push_back(std::to_string(feeder_.getNbUncommitedData()));
        break;
      case "versioning"_act:
        res->values.push_back(feeder_.versioning() ? "true" : "false");
        break;
      default:
        res->code = UNKNOW_ACTION;
      }

      return true;
    }(compat::onto_ros::getServicePointer(req), compat::onto_ros::getServicePointer(res));
  }

  bool RosInterface::conversionHandle(compat::onto_ros::ServiceWrapper<compat::OntologeniusConversion::Request>& req,
                                      compat::onto_ros::ServiceWrapper<compat::OntologeniusConversion::Response>& res)
  {
    return [this](auto&& req, auto&& res) {
      if(req->values_int.empty() == false)
      {
        if(req->source == req->INDIVIDUALS)
          res->values_str = onto_->individuals_.getIdentifiers(req->values_int);
        else if(req->source == req->CLASSES)
          res->values_str = onto_->classes_.getIdentifiers(req->values_int);
        else if(req->source == req->DATA_PROPERTIES)
          res->values_str = onto_->data_properties_.getIdentifiers(req->values_int);
        else if(req->source == req->OBJECT_PROPERTIES)
          res->values_str = onto_->object_properties_.getIdentifiers(req->values_int);
        else if(req->source == req->LITERAL)
          res->values_str = onto_->literals_.getIdentifiers(req->values_int);
        else
          return false;
      }

      if(req->values_str.empty() == false)
      {
        if(req->source == req->INDIVIDUALS)
          res->values_int = onto_->individuals_.getIndexes(req->values_str);
        else if(req->source == req->CLASSES)
          res->values_int = onto_->classes_.getIndexes(req->values_str);
        else if(req->source == req->DATA_PROPERTIES)
          res->values_int = onto_->data_properties_.getIndexes(req->values_str);
        else if(req->source == req->OBJECT_PROPERTIES)
          res->values_int = onto_->object_properties_.getIndexes(req->values_str);
        else if(req->source == req->LITERAL)
          res->values_int = onto_->literals_.getIndexes(req->values_str);
        else
          return false;
      }

      return true;
    }(compat::onto_ros::getServicePointer(req), compat::onto_ros::getServicePointer(res));
  }

  /***************
   *
   * Threads
   *
   ***************/

  void RosInterface::feedThread()
  {
    auto pub_feeder = compat::onto_ros::Publisher<std_msgs_compat::String>(getTopicName("feeder_notifications"), PUB_QUEU_SIZE);

    bool feeder_end = true;
#ifdef ONTO_TEST
    end_feed_ = false;
#endif

    compat::onto_ros::Rate wait(static_cast<double>(feeder_rate_));
    while(compat::onto_ros::Node::ok() && (onto_->isInit(false) == false) && (run_ == true))
    {
      wait.sleep();
    }

    auto& node = compat::onto_ros::Node::get();

    auto time = node.currentTime();
    feeder_.store("[add]myself|", {time.seconds(), time.nanoseconds()});
    if(name_.empty() == false)
      feeder_.store("[add]myself|=|" + name_, {time.seconds(), time.nanoseconds()});
    feeder_mutex_.lock();
    feeder_.run();
    feeder_mutex_.unlock();

    std_msgs_compat::String msg;

    while(compat::onto_ros::Node::ok() && (run_ == true))
    {
      feeder_mutex_.lock();
      const bool run = feeder_.run();
      if((run == true) && (run_ == true))
      {
        if(feeder_end == true)
          feeder_end = false;

        const std::vector<std::string> notifications = feeder_.getNotifications();
        for(auto notif : notifications)
        {
          Display::error("[Feeder]" + notif);
          if(name_.empty() == false)
            notif = "[" + name_ + "]" + notif;
          msg.data = notif;
          pub_feeder.publish(msg);
        }

        auto echo = feeder_.getValidRelations();
        feeder_echo_.add(echo);
        auto explanations = feeder_.getExplanations();
        feeder_echo_.add(explanations);

        subscriber_.add(explanations);
        for(auto& fact : echo)
          subscriber_.add(fact.first);
      }
      else if(feeder_end == false)
      {
        reasoner_mutex_.lock();
        reasoners_.runPostReasoners();
        reasoner_mutex_.unlock();
#ifdef ONTO_TEST
        end_feed_ = true;
#endif

        feeder_end = true;
        auto synchro_msgs = feeder_.getSynchroMsgs();
        for(auto& synchro_msg : synchro_msgs)
        {
          msg.data = synchro_msg;
          feeder_end_pub_.publish(msg);
        }
      }

      if((run == true) && (run_ == true))
        feeder_echo_.publish();

      feeder_mutex_.unlock();

      if(compat::onto_ros::Node::ok() && (run_ == true) && (run == false))
        wait.sleep();
    }
  }

  void RosInterface::periodicReasoning()
  {
    auto pub_reasoner = compat::onto_ros::Publisher<std_msgs_compat::String>(getTopicName("reasoner_notifications", name_), PUB_QUEU_SIZE);
    auto pub_explanation = compat::onto_ros::Publisher<compat::OntologeniusExplanation>(getTopicName("insert_explanations", name_), PUB_QUEU_SIZE);

    compat::onto_ros::Rate wait(10);

    while(compat::onto_ros::Node::ok() && (onto_->isInit(false) == false) && (run_ == true))
    {
      wait.sleep();
    }

    compat::onto_ros::Rate r(100);
    std_msgs_compat::String msg;

    compat::OntologeniusExplanation expl_msg;

    while(compat::onto_ros::Node::ok() && (run_ == true))
    {
      reasoner_mutex_.lock();
      reasoners_.runPeriodicReasoners();

      auto notifications = reasoners_.getNotifications();
      for(auto& notif : notifications)
      {
        switch(notif.first)
        {
        case notification_debug: std::cout << "[Reasoners]" << notif.second << std::endl; break;
        case notification_info: Display::info("[Reasoners]" + notif.second); break;
        case notification_warning: Display::warning("[Reasoners]" + notif.second); break;
        case notification_error: Display::error("[Reasoners]" + notif.second); break;
        }
        msg.data = notif.second;
        pub_reasoner.publish(msg);
      }

      auto explanations = reasoners_.getExplanations();
      subscriber_.add(explanations);
      for(auto& explanation : explanations)
      {
        expl_msg.fact = explanation.first;
        expl_msg.cause = explanation.second;
        pub_explanation.publish(expl_msg);
      }

      reasoner_mutex_.unlock();

      if(compat::onto_ros::Node::ok() && (run_ == true))
        r.sleep();
    }
  }

  /***************
   *
   * Utility
   *
   ****************/

  void RosInterface::removeUselessSpace(std::string& text)
  {
    while((text[0] == ' ') && (text.empty() == false))
      text.erase(0, 1);

    while((text.back() == ' ') && (text.empty() == false))
      text.erase(text.size() - 1, 1);
  }

} // namespace ontologenius