#include <gtest/gtest.h>
#include <set>
#include <string>
#include <vector>

#include "ontologenius/core/ontoGraphs/Graphs/OntologyGraphs.h"
#include "ontologenius/core/ontologyIO/Owl/OntologyOwlReader.h"
#include "ontologenius/core/ontologyIO/Owl/writers/OwlNamespaceContext.h"
#include "ontologenius/core/utility/error_code.h"

using namespace ontologenius;

TEST(feature_owl_namespace, resolvesAliasesFragmentsAndPropertyNamespaces)
{
  const std::string xml = R"(
    <r:RDF xmlns:r="http://www.w3.org/1999/02/22-rdf-syntax-ns#"
           xmlns:o="http://www.w3.org/2002/07/owl#"
           xmlns:s="http://www.w3.org/2000/01/rdf-schema#"
           xmlns="http://example.org/local#"
           xmlns:p="http://example.org/property#"
           xml:base="http://example.org/base">
      <o:Ontology r:about="http://example.org/ontology"/>
      <o:Class r:about="#Animal"/>
      <o:Class r:ID="Dog">
        <s:subClassOf r:resource="#Animal"/>
      </o:Class>
      <o:NamedIndividual r:about="#fido">
        <r:type r:resource="#Dog"/>
        <p:knows r:resource="#rex"/>
        <nickname r:datatype="http://www.w3.org/2001/XMLSchema#string">Fido</nickname>
      </o:NamedIndividual>
      <o:NamedIndividual r:about="#rex">
        <p:knows xmlns:p="http://example.org/other#" r:resource="#fido"/>
      </o:NamedIndividual>
    </r:RDF>)";

  OntologyGraphs graphs;
  OntologyOwlReader reader(&graphs);
  reader.setDisplay(false);
  ASSERT_EQ(reader.readFromUri(xml, "example.owl"), NO_ERROR);
  ASSERT_EQ(reader.readFromUri(xml, "example.owl", true), NO_ERROR);

  auto* dog = graphs.classes_.findBranch("Dog");
  auto* animal = graphs.classes_.findBranch("Animal");
  auto* fido = graphs.individuals_.findBranch("fido");
  auto* knows = graphs.object_properties_.findBranch("knows");
  auto* nickname = graphs.data_properties_.findBranch("nickname");
  ASSERT_NE(dog, nullptr);
  ASSERT_NE(animal, nullptr);
  ASSERT_NE(fido, nullptr);
  ASSERT_NE(knows, nullptr);
  ASSERT_NE(nickname, nullptr);
  EXPECT_EQ(dog->namespaces_, std::set<std::string>{"http://example.org/base"});
  EXPECT_EQ(animal->namespaces_, std::set<std::string>{"http://example.org/base"});
  EXPECT_EQ(fido->namespaces_, std::set<std::string>{"http://example.org/base"});
  EXPECT_EQ(knows->namespaces_, (std::set<std::string>{"http://example.org/property", "http://example.org/other"}));
  EXPECT_EQ(nickname->namespaces_, std::set<std::string>{"http://example.org/local"});
  ASSERT_EQ(dog->mothers_.size(), 1u);
  EXPECT_EQ(dog->mothers_[0].elem, animal);
  ASSERT_EQ(fido->is_a_.size(), 1u);
  EXPECT_EQ(fido->is_a_[0].elem, dog);
  ASSERT_EQ(fido->object_relations_.size(), 1u);
  EXPECT_EQ(fido->object_relations_[0].first, knows);
  EXPECT_EQ(fido->object_relations_[0].second->value(), "rex");
  OwlNamespaceContext context(&graphs, "urn:default", "http://example.org/base", true);
  EXPECT_TRUE(context.selected(fido));
  EXPECT_EQ(context.iri("fido"), "http://example.org/base#fido");
}

TEST(feature_owl_namespace, ontologyAndDefaultNamespaceFallbacks)
{
  OntologyGraphs graphs;
  OntologyOwlReader reader(&graphs);
  reader.setDisplay(false);
  const std::string ontology_base = R"(
    <r:RDF xmlns:r="http://www.w3.org/1999/02/22-rdf-syntax-ns#"
           xmlns:o="http://www.w3.org/2002/07/owl#">
      <o:Ontology r:about="test_anonymous"/>
      <o:Class r:about="#Thing"/>
    </r:RDF>)";
  const std::string default_base = R"(
    <r:RDF xmlns:r="http://www.w3.org/1999/02/22-rdf-syntax-ns#"
           xmlns:o="http://www.w3.org/2002/07/owl#"
           xmlns="http://example.org/default#">
      <o:Ontology r:about=""/>
      <o:Class r:about="#Thing"/>
    </r:RDF>)";
  ASSERT_EQ(reader.readFromUri(ontology_base, "ontology.owl"), NO_ERROR);
  ASSERT_EQ(reader.readFromUri(default_base, "default.owl"), NO_ERROR);
  auto* thing = graphs.classes_.findBranch("Thing");
  ASSERT_NE(thing, nullptr);
  EXPECT_EQ(thing->namespaces_, (std::set<std::string>{"test_anonymous", "http://example.org/default"}));
}

TEST(feature_owl_namespace, supportsDefaultOwlNamespaceAndNestedBase)
{
  const std::string xml = R"(
    <rdf:RDF xmlns:rdf="http://www.w3.org/1999/02/22-rdf-syntax-ns#"
             xmlns="http://www.w3.org/2002/07/owl#" xml:base="http://example.org/outer">
      <Ontology rdf:about="http://example.org/outer"/>
      <Class rdf:about="#Outer"/>
      <Class xml:base="http://example.org/inner" rdf:about="#Inner"/>
    </rdf:RDF>)";
  OntologyGraphs graphs;
  OntologyOwlReader reader(&graphs);
  reader.setDisplay(false);
  ASSERT_EQ(reader.readFromUri(xml, "default-owl.owl"), NO_ERROR);
  auto* outer = graphs.classes_.findBranch("Outer");
  auto* inner = graphs.classes_.findBranch("Inner");
  ASSERT_NE(outer, nullptr);
  ASSERT_NE(inner, nullptr);
  EXPECT_EQ(outer->namespaces_, std::set<std::string>{"http://example.org/outer"});
  EXPECT_EQ(inner->namespaces_, std::set<std::string>{"http://example.org/inner"});
}

TEST(feature_owl_namespace, honorsShadowedPrefixes)
{
  const std::string xml = R"(
    <rdf:RDF xmlns:rdf="http://www.w3.org/1999/02/22-rdf-syntax-ns#"
             xmlns:owl="http://www.w3.org/2002/07/owl#"
             xmlns:real="http://www.w3.org/2002/07/owl#" xml:base="http://example.org/base">
      <owl:Ontology rdf:about="http://example.org/base"/>
      <real:Class rdf:about="#Animal"/>
      <owl:Class xmlns:owl="http://example.org/custom#" rdf:about="#NotAnOwlClass"/>
      <real:NamedIndividual rdf:about="#fido">
        <owl:knows xmlns:owl="http://example.org/relations#" rdf:resource="#rex"/>
      </real:NamedIndividual>
    </rdf:RDF>)";
  OntologyGraphs graphs;
  OntologyOwlReader reader(&graphs);
  reader.setDisplay(false);
  ASSERT_EQ(reader.readFromUri(xml, "shadowed.owl"), NO_ERROR);
  ASSERT_EQ(reader.readFromUri(xml, "shadowed.owl", true), NO_ERROR);
  EXPECT_NE(graphs.classes_.findBranch("Animal"), nullptr);
  EXPECT_EQ(graphs.classes_.findBranch("NotAnOwlClass"), nullptr);
  auto* knows = graphs.object_properties_.findBranch("knows");
  ASSERT_NE(knows, nullptr);
  EXPECT_EQ(knows->namespaces_, std::set<std::string>{"http://example.org/relations"});
}

TEST(feature_owl_namespace, resolvesImportAliasesAndRejectsMalformedXml)
{
  OntologyGraphs graphs;
  OntologyOwlReader reader(&graphs);
  reader.setDisplay(false);
  const std::string xml = R"(
    <r:RDF xmlns:r="http://www.w3.org/1999/02/22-rdf-syntax-ns#"
           xmlns:o="http://www.w3.org/2002/07/owl#">
      <o:Ontology r:about="http://example.org/test">
        <o:imports r:resource="http://example.org/import"/>
      </o:Ontology>
    </r:RDF>)";
  EXPECT_EQ(reader.getImportsFromRaw(xml), std::vector<std::string>{"http://example.org/import"});
  EXPECT_NE(reader.readFromUri("<broken>", "broken.owl"), NO_ERROR);
}
