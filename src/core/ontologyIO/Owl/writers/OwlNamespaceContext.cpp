#include "ontologenius/core/ontologyIO/Owl/writers/OwlNamespaceContext.h"

#include <set>
#include <shared_mutex>
#include <string>

namespace ontologenius {

  namespace {
    template<typename G, typename F>
    void forEachBranch(G& graph, F&& func)
    {
      const std::shared_lock<std::shared_timed_mutex> lock(graph.mutex_);
      for(auto* branch : graph.get())
        func(branch);
    }
  } // namespace

  OwlNamespaceContext::OwlNamespaceContext(OntologyGraphs* graphs,
                                           const std::string& default_ns,
                                           const std::string& current_ns,
                                           bool filtered) : default_ns_(default_ns),
                                                            current_ns_(current_ns),
                                                            filtered_(filtered)
  {
    auto record = [this](const ValuedNode* node) {
      auto& namespaces = name_namespaces_[node->value()];
      namespaces.insert(node->namespaces_.begin(), node->namespaces_.end());
      if(node->namespaces_.empty())
        namespaces.insert(default_ns_);
    };

    forEachBranch(graphs->classes_, record);
    forEachBranch(graphs->individuals_, record);
    forEachBranch(graphs->object_properties_, record);
    forEachBranch(graphs->data_properties_, record);
  }

  std::string OwlNamespaceContext::iri(const std::string& name)
  {
    std::string ns = default_ns_;
    auto it = name_namespaces_.find(name);
    if(it != name_namespaces_.end() && !it->second.empty())
      ns = (it->second.count(current_ns_) != 0) ? current_ns_ : *it->second.begin();

    if(filtered_ && ns != current_ns_)
      imports_.insert(ns);
    return ns + "#" + name;
  }

  bool OwlNamespaceContext::selected(const ValuedNode* node) const
  {
    if(!filtered_)
      return true;
    if(node->namespaces_.empty())
      return current_ns_ == default_ns_;
    return node->namespaces_.count(current_ns_) != 0;
  }

  std::set<std::string> OwlNamespaceContext::getNamespaces(OntologyGraphs* graphs, const std::string& default_ns)
  {
    std::set<std::string> res;
    auto record = [&res, &default_ns](const ValuedNode* node) {
      if(node->namespaces_.empty())
        res.insert(default_ns);
      else
        res.insert(node->namespaces_.begin(), node->namespaces_.end());
    };

    forEachBranch(graphs->classes_, record);
    forEachBranch(graphs->individuals_, record);
    forEachBranch(graphs->object_properties_, record);
    forEachBranch(graphs->data_properties_, record);
    res.insert(default_ns);
    return res;
  }

} // namespace ontologenius
