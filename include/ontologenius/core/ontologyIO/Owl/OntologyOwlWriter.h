#ifndef ONTOLOGENIUS_ONTOLOGYOWLWRITER_H
#define ONTOLOGENIUS_ONTOLOGYOWLWRITER_H

#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "ontologenius/core/ontoGraphs/Graphs/OntologyGraphs.h"
#include "ontologenius/core/ontologyIO/Owl/writers/OwlNamespaceContext.h"

namespace ontologenius {

  class Ontology;

  class OntologyOwlWriter
  {
  public:
    explicit OntologyOwlWriter(OntologyGraphs* graphs);
    ~OntologyOwlWriter() = default;

    void setFileName(const std::string& name) { file_name_ = name; }
    std::string getFileName() const { return file_name_; }
    void setDefaultNamespace(const std::string& ns) { default_ns_ = ns; }
    std::string getDefaultNamespace() const { return default_ns_; }

    /**
     * ns_option:
     *  - empty: every concept is written in a single file
     *  - SPLIT_OPTION: one file per namespace, with the proper imports
     *  - other: only the concepts of this namespace are written in a single file
     */
    void write(const std::string& file_name = "none", const std::string& ns_option = "");

    static constexpr const char* SPLIT_OPTION = "split";
    static constexpr const char* DEFAULT_NAMESPACE = "urn:absolute:ontologenius";

  private:
    OntologyGraphs* graphs_;
    std::string default_ns_;

    std::string file_name_;
    FILE* file_;

    std::string getNamespaceFileName(const std::string& ns) const;
    void writeFile(const std::string& file_name,
                   OwlNamespaceContext& context,
                   const std::string& base_ns,
                   const std::map<std::string, std::string>& ns_files);
    void writeStart(const std::string& ns, const std::vector<std::string>& imports);
    void writeEnd();
    void writeBanner(const std::string& name);
    void writeString(const std::string& text);
  };

} // namespace ontologenius

#endif // ONTOLOGENIUS_ONTOLOGYOWLWRITER_H
