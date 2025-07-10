/*
 * simplegrid3d.h
 *
 * Purpose: simple 3D graph for warehouse maps
 * Created for 3D UAV planning system
 */

#pragma once
#include "grid.h"

class SimpleGrid3D : public Grid {
protected:
  std::string filename;
  int d; // depth (z-dimension)

  void init();
  void setBasicParams();
  void createNodes();
  void createEdges();
  virtual void setStartGoal();

  // Helper methods for 3D coordinate conversion
  int linearizeCoordinate(int x, int y, int z) const;
  std::tuple<int, int, int> getCoordinate(int id) const;
  bool isValidCoordinate(int x, int y, int z) const;

public:
  SimpleGrid3D(std::string _filename);
  SimpleGrid3D(std::string _filename, std::mt19937* _MT);
  ~SimpleGrid3D();

  // Getters
  int getD() { return d; }
  void setSize3D(int _w, int _h, int _d);
  
  // 3D distance calculation
  static int manhattanDist3D(Node* v, Node* u);
  int dist(Node* v1, Node* v2) override { return manhattanDist3D(v1, v2); }

  // for iterative MAPF
  virtual Node* getNewGoal(Node* v);

  std::string getMapName() { return filename; }
  std::string logStr() override;
}; 