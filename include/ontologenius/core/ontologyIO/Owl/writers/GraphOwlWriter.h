#ifndef ONTOLOGENIUS_NODEOWLWRITER_H
#define ONTOLOGENIUS_NODEOWLWRITER_H

#include <cstddef>
#include <cstdio>
#include <string>

#include "ontologenius/core/ontoGraphs/Branchs/Elements.h"
#include "ontologenius/core/ontoGraphs/Branchs/LiteralNode.h"
#include "ontologenius/core/ontoGraphs/Branchs/ValuedNode.h"
#include "ontologenius/core/ontologyIO/Owl/writers/OwlNamespaceContext.h"

namespace ontologenius {

  class GraphOwlWriter
  {
  public:
    GraphOwlWriter(FILE* file,
                  OwlNamespaceContext* ns,
                  const std::string& key) : file_(file),
                                            ns_(ns),
                                            key_(key) {}
    ~GraphOwlWriter() = default;

    FILE* file_;
    OwlNamespaceContext* ns_;
    std::string key_;

    void writeBranchStart(const std::string& value) const;
    void writeBranchEnd() const;

    std::string getRdfResource(const std::string& value) const;
    std::string getRdfDatatype(LiteralType* type);

    template<typename T>
    void writeSingleResource(const std::string& key, const SingleElement<T>& element, size_t level = 2)
    {
      if(element.inferred == false)
        writeString("<" + key + getProba(element) + " " + getRdfResource(element.elem->value()) + "/>\n", level);
    }

    void writeDictionary(ValuedNode* node) const;
    void writeMutedDictionary(ValuedNode* node) const;
    void writeCommentDictionary(ValuedNode* node) const;

    void writeString(const std::string& text, size_t level = 0) const;

    template<typename T>
    std::string getProba(const SingleElement<T>& element)
    {
      return (element < 1.0) ? " onto:probability=\"" + std::to_string(element.probability) + "\"" : "";
    }

    template<typename T, typename U>
    std::string getProba(const PairElement<T, U>& element)
    {
      return (element < 1.0) ? " onto:probability=\"" + std::to_string(element.probability) + "\"" : "";
    }
  };

} // namespace ontologenius

#endif // ONTOLOGENIUS_NODEOWLWRITER_H
