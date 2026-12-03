require "garnet-content"
require "garnet-math"
require "./garnet-navigation/grid"
require "./garnet-navigation/navmesh"
require "./garnet-navigation/crowd"

Garnet::Content::Importer.register(
  Garnet::Content::Importer.loader("navmesh", [".navmesh.json"], Garnet::Navigation::NavMesh))
