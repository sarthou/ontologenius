#include "ontologenius/core/ontologyIO/Owl/OntologyOwlWriter.h"

#include <array>
#include <cctype>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "ontologenius/core/ontoGraphs/Graphs/OntologyGraphs.h"
#include "ontologenius/core/ontologyIO/Owl/writers/AnnotationOwlWriter.h"
#include "ontologenius/core/ontologyIO/Owl/writers/ClassOwlWriter.h"
#include "ontologenius/core/ontologyIO/Owl/writers/DataPropertiesOwlWriter.h"
#include "ontologenius/core/ontologyIO/Owl/writers/IndividualOwlWriter.h"
#include "ontologenius/core/ontologyIO/Owl/writers/ObjectPropertiesOwlWriter.h"
#include "ontologenius/core/ontologyIO/Owl/writers/OwlNamespaceContext.h"
#include "ontologenius/core/ontologyIO/Owl/writers/RuleOwlWriter.h"
#include "ontologenius/graphical/Display.h"

namespace ontologenius {

  OntologyOwlWriter::OntologyOwlWriter(OntologyGraphs* graphs) : graphs_(graphs),
                                                                 default_ns_(DEFAULT_NAMESPACE),
                                                                 file_(nullptr)
  {}

  void OntologyOwlWriter::write(const std::string& file_name, const std::string& ns_option)
  {
    if(file_name != "none")
      file_name_ = file_name;

    if(file_name_ == "none")
      return;

    if(ns_option.empty())
    {
      OwlNamespaceContext context(graphs_, default_ns_);
      writeFile(file_name_, context, default_ns_, {});
    }
    else if(ns_option == SPLIT_OPTION)
    {
      const std::set<std::string> namespaces = OwlNamespaceContext::getNamespaces(graphs_, default_ns_);
      std::map<std::string, std::string> ns_files;
      for(const auto& ns : namespaces)
        ns_files[ns] = getNamespaceFileName(ns);

      for(const auto& ns : namespaces)
      {
        OwlNamespaceContext context(graphs_, default_ns_, ns, true);
        writeFile(ns_files[ns], context, ns, ns_files);
      }
    }
    else
    {
      OwlNamespaceContext context(graphs_, default_ns_, ns_option, true);
      writeFile(file_name_, context, ns_option, {});
    }
  }

  std::string OntologyOwlWriter::getNamespaceFileName(const std::string& ns) const
  {
    std::string suffix;
    for(const char c : ns)
      suffix += (std::isalnum(static_cast<unsigned char>(c)) != 0) ? c : '_';

    const std::filesystem::path path(file_name_);
    const std::string extension = path.has_extension() ? path.extension().string() : ".owl";
    return (path.parent_path() / (path.stem().string() + "_" + suffix + extension)).string();
  }

  void OntologyOwlWriter::writeFile(const std::string& file_name,
                                    OwlNamespaceContext& context,
                                    const std::string& base_ns,
                                    const std::map<std::string, std::string>& ns_files)
  {
    FILE* out = fopen(file_name.c_str(), "w");
    if(out == nullptr)
    {
      Display::error("Fail to open file : ", false);
      std::cout << file_name << std::endl;
      return;
    }

    // the body is written first to know which namespaces have to be imported
    file_ = tmpfile();
    if(file_ == nullptr)
    {
      Display::error("Fail to create a temporary file");
      fclose(out);
      return;
    }
    OwlNamespaceContext* ns = &context;

    writeBanner("Annotations Properties");
    AnnotationOwlWriter annotations(&graphs_->object_properties_, &graphs_->data_properties_, file_, ns);
    annotations.write();

    writeBanner("Object Properties");
    ObjectPropertiesOwlWriter object_properties(&graphs_->object_properties_, file_, ns);
    object_properties.write();

    writeBanner("Data properties");
    DataPropertiesOwlWriter data_properties(&graphs_->data_properties_, file_, ns);
    data_properties.write();

    writeBanner("Classes");
    ClassOwlWriter classes(&graphs_->classes_, file_, ns);
    classes.write();

    writeBanner("Individuals");
    IndividualOwlWriter individuals(&graphs_->individuals_, file_, ns);
    individuals.write();

    writeBanner("General axioms");
    classes.writeGeneralAxioms();
    individuals.writeGeneralAxioms();

    writeBanner("Rules");
    RuleOwlWriter rules(&graphs_->rules_, file_, ns);
    rules.write();

    FILE* body = file_;
    file_ = out;

    std::vector<std::string> imports;
    for(const auto& imported_ns : context.getImports())
    {
      const auto it = ns_files.find(imported_ns);
      imports.push_back((it != ns_files.end()) ? std::filesystem::absolute(it->second).string() : imported_ns);
    }

    writeStart(base_ns, imports);

    rewind(body);
    std::array<char, 4096> buffer{};
    size_t nb_read = 0;
    while((nb_read = fread(buffer.data(), sizeof(char), buffer.size(), body)) > 0)
      fwrite(buffer.data(), sizeof(char), nb_read, file_);
    fclose(body);

    writeEnd();

    Display::success("ontology loaded in : ", false);
    std::cout << file_name << std::endl;

    fclose(file_);
    file_ = nullptr;
  }

  void OntologyOwlWriter::writeStart(const std::string& ns, const std::vector<std::string>& imports)
  {
    std::string ontology = "<owl:Ontology rdf:about=\"" + ns + "\"";
    if(imports.empty())
      ontology += "/>";
    else
    {
      ontology += ">\n";
      for(const auto& import : imports)
        ontology += "        <owl:imports rdf:resource=\"" + import + "\"/>\n";
      ontology += "    </owl:Ontology>";
    }

    const std::string tmp = "<?xml version=\"1.0\"?> \n\
<rdf:RDF xmlns=\"" + ns +
                            "#\" \n\
     xmlns:rdf=\"http://www.w3.org/1999/02/22-rdf-syntax-ns#\"\n\
     xmlns:owl=\"http://www.w3.org/2002/07/owl#\"\n\
     xmlns:xml=\"http://www.w3.org/XML/1998/namespace\"\n\
     xmlns:xsd=\"http://www.w3.org/2001/XMLSchema#\"\n\
     xmlns:rdfs=\"http://www.w3.org/2000/01/rdf-schema#\"\n\
     xmlns:swrl=\"http://www.w3.org/2003/11/swrl#\"\n\
     xmlns:swrlb=\"http://www.w3.org/2003/11/swrlb#\"\n\
     xmlns:onto=\"" + ns + "#\">\n\
    " + ontology + "\n\n\n\n";
    writeString(tmp);
  }

  void OntologyOwlWriter::writeEnd()
  {
    const std::string tmp = "</rdf:RDF> \n\n\n\n\
<!-- Generated by the ontologenius https://sarthou.github.io/ontologenius/ -->\n";
    writeString(tmp);
  }

  void OntologyOwlWriter::writeBanner(const std::string& name)
  {
    const std::string tmp = "    <!--\n\
    ///////////////////////////////////////////////////////////////////////////////////////\n\
    //\n\
    // " + name + "\n\
    //\n\
    ///////////////////////////////////////////////////////////////////////////////////////\n\
     -->\n\n\n\n\n";
    writeString(tmp);
  }

  void OntologyOwlWriter::writeString(const std::string& text)
  {
    if(file_ != nullptr)
      fwrite(text.c_str(), sizeof(char), text.size(), file_);
  }

} // namespace ontologenius
