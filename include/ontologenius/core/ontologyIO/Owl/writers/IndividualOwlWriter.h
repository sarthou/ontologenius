#ifndef ONTOLOGENIUS_INDIVIDUALWRITER_H
#define ONTOLOGENIUS_INDIVIDUALWRITER_H

#include <cstdio>
#include <string>
#include <vector>

#include "ontologenius/core/ontologyIO/Owl/writers/GraphOwlWriter.h"

namespace ontologenius {

  class IndividualGraph;
  class IndividualBranch;

  class IndividualOwlWriter : public GraphOwlWriter
  {
  public:
    IndividualOwlWriter(IndividualGraph* individual_graph, FILE* file, OwlNamespaceContext* ns);
    ~IndividualOwlWriter() = default;

    void write();
    void writeGeneralAxioms();

  private:
    IndividualGraph* individual_graph_;

    void writeIndividual(IndividualBranch* branch);
    void writeType(IndividualBranch* branch);
    void writeObjectProperties(IndividualBranch* branch);
    void writeDataProperties(IndividualBranch* branch);
    void writeSameAs(IndividualBranch* branch);
    void writeDistincts(std::vector<IndividualBranch*>& individuals);
    void getDistincts(IndividualBranch* individual, std::vector<std::string>& distincts_current);
  };

} // namespace ontologenius

#endif // ONTOLOGENIUS_INDIVIDUALWRITER_H
