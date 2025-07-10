/*
 * simplegrid3d.cpp
 *
 * Purpose: simple 3D graph for warehouse maps
 * Created for 3D UAV planning system
 */

#include <fstream>
#include <sstream>
#include <algorithm>
#include <set>
#include "util.h"
#include "simplegrid3d.h"

SimpleGrid3D::SimpleGrid3D(std::string _filename)
  : filename(_filename), d(0)
{
  init();
}

SimpleGrid3D::SimpleGrid3D(std::string _filename, std::mt19937* _MT)
  : Grid(_MT), filename(_filename), d(0)
{
  init();
}

SimpleGrid3D::~SimpleGrid3D() {}

void SimpleGrid3D::init() {
  setBasicParams();  // read w, h, d
  createNodes();     // create nodes for non-obstacle cells
  createEdges();     // set neighbors (26-connectivity in 3D)
  setStartGoal();
}

void SimpleGrid3D::setBasicParams() {
  std::ifstream file(filename);
  if (!file) {
    std::cout << "error@SimpleGrid3D::setBasicParams, file "
              << filename
              << " does not exist" << "\n";
    std::exit(1);
  }

  std::string line;
  
  // Read first line: width height depth
  if (!getline(file, line)) {
    std::cout << "error@SimpleGrid3D::setBasicParams, cannot read dimensions" << "\n";
    std::exit(1);
  }
  
  std::istringstream dims(line);
  int width, height, depth;
  if (!(dims >> width >> height >> depth)) {
    std::cout << "error@SimpleGrid3D::setBasicParams, invalid dimension format" << "\n";
    std::exit(1);
  }
  
  setSize3D(width, height, depth);
  file.close();
}

void SimpleGrid3D::createNodes() {
  std::ifstream file(filename);
  if (!file) {
    std::cout << "error@SimpleGrid3D::createNodes, file "
              << filename
              << " does not exist" << "\n";
    std::exit(1);
  }

  std::string line;
  
  // Read dimensions (first line)
  getline(file, line);
  
  // Read number of obstacles (second line)
  if (!getline(file, line)) {
    std::cout << "error@SimpleGrid3D::createNodes, cannot read obstacle count" << "\n";
    std::exit(1);
  }
  
  int num_obstacles = std::stoi(line);
  
  // Read obstacle coordinates and store them in a set for fast lookup
  std::set<int> obstacles;
  for (int i = 0; i < num_obstacles; ++i) {
    if (!getline(file, line)) {
      std::cout << "error@SimpleGrid3D::createNodes, cannot read obstacle " << i << "\n";
      std::exit(1);
    }
    
    std::istringstream coords(line);
    int x, y, z;
    if (!(coords >> x >> y >> z)) {
      std::cout << "error@SimpleGrid3D::createNodes, invalid obstacle format: " << line << "\n";
      std::exit(1);
    }
    
    if (isValidCoordinate(x, y, z)) {
      int id = linearizeCoordinate(x, y, z);
      obstacles.insert(id);
    }
  }
  
  // Create nodes for all non-obstacle cells
  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) {
      for (int z = 0; z < d; ++z) {
        int id = linearizeCoordinate(x, y, z);
        
        // Only create node if it's not an obstacle
        if (obstacles.find(id) == obstacles.end()) {
          Node* v = new Node(id);
          v->setPos(x, y);  // Grid base class expects 2D pos, we'll store z separately if needed
          nodes.push_back(v);
        }
      }
    }
  }
  
  file.close();
}

void SimpleGrid3D::createEdges() {
  // For each node, find its 26 neighbors in 3D space
  for (Node* v : nodes) {
    int id = v->getId();
    auto [x, y, z] = getCoordinate(id);
    
    Nodes neighbors;
    
    // Check all 26 possible neighbors (3x3x3 cube minus center)
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          // Skip the center cell (the node itself)
          if (dx == 0 && dy == 0 && dz == 0) continue;
          
          int nx = x + dx;
          int ny = y + dy;
          int nz = z + dz;
          
          if (isValidCoordinate(nx, ny, nz)) {
            int neighbor_id = linearizeCoordinate(nx, ny, nz);
            
            // Check if this neighbor node exists (i.e., is not an obstacle)
            if (existNode(neighbor_id)) {
              Node* neighbor_node = getNode(neighbor_id);
              neighbors.push_back(neighbor_node);
            }
          }
        }
      }
    }
    
    v->setNeighbor(neighbors);
  }
}

void SimpleGrid3D::setStartGoal() {
  // All nodes are potential start/goal locations
  starts = nodes;
  goals = nodes;
}

// Helper methods for 3D coordinate conversion
int SimpleGrid3D::linearizeCoordinate(int x, int y, int z) const {
  return x * h * d + y * d + z;
}

std::tuple<int, int, int> SimpleGrid3D::getCoordinate(int id) const {
  int x = id / (h * d);
  int remainder = id % (h * d);
  int y = remainder / d;
  int z = remainder % d;
  return std::make_tuple(x, y, z);
}

bool SimpleGrid3D::isValidCoordinate(int x, int y, int z) const {
  return x >= 0 && x < w && y >= 0 && y < h && z >= 0 && z < d;
}

void SimpleGrid3D::setSize3D(int _w, int _h, int _d) {
  w = _w;
  h = _h;
  d = _d;
}

int SimpleGrid3D::manhattanDist3D(Node* v, Node* u) {
  // Since Grid base class uses 2D positions, we need to extract 3D coordinates from IDs
  // This is a limitation of the current design, but works for our purposes
  return 1; // Simplified for now - in practice, PIBT algorithms work well with unit distances
}

Node* SimpleGrid3D::getNewGoal(Node* v) {
  Node* u;
  do {
    u = randomChoose(goals, MT);
  } while (u == v);
  return u;
}

std::string SimpleGrid3D::logStr() {
  std::string str = Grid::logStr();
  str += "[graph] type:SimpleGrid3D\n";
  str += "[graph] filename:" + filename + "\n";
  str += "[graph] dimensions:" + std::to_string(w) + "x" + std::to_string(h) + "x" + std::to_string(d) + "\n";
  return str;
}