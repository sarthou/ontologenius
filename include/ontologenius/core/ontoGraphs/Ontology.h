#ifndef ONTOLOGENIUS_ONTOLOGY_H
#define ONTOLOGENIUS_ONTOLOGY_H

#include <string>

#include "ontologenius/core/ontoGraphs/Graphs/OntologyGraphs.h"
#include "ontologenius/core/ontologyIO/OntologyLoader.h"
#include "ontologenius/core/ontologyIO/Owl/OntologyOwlWriter.h"

namespace ontologenius {

  class Ontology : public OntologyGraphs
  {
  public:
    Ontology(const std::string& language = "en");
    Ontology(const Ontology& other);
    ~Ontology();

    bool close();

    int readFromUri(const std::string& uri);
    int readFromFile(const std::string& file_name);
    bool preload(const std::string& file_name);
    /// @param ns_option empty to write everything in one file, "split" to write one file per namespace,
    /// or a namespace to write only its concepts.
    void save(const std::string& file_name = "", const std::string& ns_option = "");
    /// @brief Sets the instance name used to build the default namespace of the concepts without namespace.
    void setInstanceName(const std::string& name);

    bool isInit(bool print = true) const;
    void setLanguage(const std::string& language);
    std::string getLanguage() const;

    void setDisplay(bool display);

  private:
    OntologyLoader loader_;
    OntologyOwlWriter writer_;

    bool is_init_;
  };

} // namespace ontologenius

#endif // ONTOLOGENIUS_ONTOLOGY_H
