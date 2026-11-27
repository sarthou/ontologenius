#ifndef ONTOLOGENIUS_OWLNAMESPACECONTEXT_H
#define ONTOLOGENIUS_OWLNAMESPACECONTEXT_H

#include <map>
#include <set>
#include <string>

#include "ontologenius/core/ontoGraphs/Branchs/ValuedNode.h"
#include "ontologenius/core/ontoGraphs/Graphs/OntologyGraphs.h"

namespace ontologenius {

  /**
   * Resolves the IRI of the concepts when writing an ontology.
   * If filtered, only the concepts declared in the current namespace are selected
   * and the other namespaces used by their relations are recorded as imports.
   * Concepts without namespace belong to the default namespace.
   */
  class OwlNamespaceContext
  {
  public:
    OwlNamespaceContext(OntologyGraphs* graphs, const std::string& default_ns, const std::string& current_ns = "", bool filtered = false);

    const std::string& getDefaultNamespace() const { return default_ns_; }
    const std::string& getCurrentNamespace() const { return current_ns_; }
    const std::set<std::string>& getImports() const { return imports_; }

    std::string iri(const std::string& name);
    bool selected(const ValuedNode* node) const;
    bool defaultSelected() const { return !filtered_ || current_ns_ == default_ns_; }

    static std::set<std::string> getNamespaces(OntologyGraphs* graphs, const std::string& default_ns);

  private:
    std::string default_ns_;
    std::string current_ns_;
    bool filtered_;
    std::set<std::string> imports_;
    std::map<std::string, std::set<std::string>> name_namespaces_;
  };

} // namespace ontologenius

#endif // ONTOLOGENIUS_OWLNAMESPACECONTEXT_H
