#include <bits/stdc++.h>
using namespace std;
using namespace std::chrono;

struct Edge {
    int to;
    double weight;
};

int n = 20;
vector<vector<Edge>> graph;

void buildGraph() {
    graph.assign(n, {});

    auto addEdge = [&](int u, int v, double w) {
        graph[u].push_back({v,w});
        graph[v].push_back({u,w});
    };
    addEdge(0,1,2);  addEdge(0,5,3);

    addEdge(1,2,2);  addEdge(1,6,3);
    addEdge(5,6,2);  addEdge(5,10,3);

    addEdge(2,3,2);  addEdge(2,7,3);
    addEdge(6,7,2);  addEdge(6,11,3);
    addEdge(10,11,2); addEdge(10,15,3);

    addEdge(3,4,2);  addEdge(3,8,3);
    addEdge(7,8,2);  addEdge(7,12,3);
    addEdge(11,12,2); addEdge(11,16,3);
    addEdge(15,16,2);

    addEdge(4,9,3);
    addEdge(8,9,2);  addEdge(8,13,3);
    addEdge(12,13,2); addEdge(12,17,3);
    addEdge(16,17,2);

    addEdge(9,14,3);
    addEdge(13,14,2); addEdge(13,18,3);
    addEdge(17,18,2);

    addEdge(14,19,3);
    addEdge(18,19,2);
}

//Dijkstra
vector<double> dijkstra(int src, vector<int>& parent) {
    vector<double> dist(n, 1e9);
    parent.assign(n, -1);

    dist[src] = 0;
    using P = pair<double,int>;
    priority_queue<P, vector<P>, greater<P>> pq;
    pq.push({0,src});

    while(!pq.empty()) {
        auto [d,u] = pq.top(); pq.pop();
        if(d > dist[u]) continue;
        for(auto e: graph[u]) {
            if(dist[e.to] > d + e.weight) {
                dist[e.to] = d + e.weight;
                parent[e.to] = u;
                pq.push({dist[e.to], e.to});
            }
        }
    }
    return dist;
}

//A*
struct State {
    int node;
    double f,g;
    bool operator>(const State& other) const {
        return f > other.f;
    }
};

double heuristic(int u, int goal) {
    return abs(goal - u);
}

pair<vector<int>, double> Astar(int start, int goal) {
    vector<double> gscore(n, 1e9);
    vector<int> parent(n, -1);
    gscore[start] = 0;

    priority_queue<State, vector<State>, greater<State>> pq;
    pq.push({start, heuristic(start,goal), 0});

    while(!pq.empty()) {
        auto cur = pq.top(); pq.pop();
        int u = cur.node;
        if(u == goal) break;
        for(auto e: graph[u]) {
            double ng = gscore[u] + e.weight;
            if(ng < gscore[e.to]) {
                gscore[e.to] = ng;
                parent[e.to] = u;
                pq.push({e.to, ng + heuristic(e.to,goal), ng});
            }
        }
    }

    vector<int> path;
    for(int v=goal; v!=-1; v=parent[v]) path.push_back(v);
    reverse(path.begin(), path.end());
    return {path, gscore[goal]};
}
int main() {
    buildGraph();

    int start, goal;
    cout << "Enter starting building (0-19): ";
    cin >> start;
    cout << "Enter destination building (0-19): ";
    cin >> goal;

    if(start<0 || start>=n || goal<0 || goal>=n) {
        cout << "Invalid building numbers!\n";
        return 0;
    }

    //Dijkstra
    auto t1 = high_resolution_clock::now();
    vector<int> parent;
    auto dist = dijkstra(start, parent);
    auto t2 = high_resolution_clock::now();
    auto dijkstra_time = duration_cast<nanoseconds>(t2 - t1).count();

    cout << "\n=== Dijkstra ===\n";
    cout << "Shortest distance = " << dist[goal] << "\nPath: ";
    vector<int> path;
    for(int v=goal; v!=-1; v=parent[v]) path.push_back(v);
    reverse(path.begin(), path.end());
    for(int x: path) cout << x << " ";
    cout << "\nExecution time: " << dijkstra_time << " ns\n";

    //A*
    auto t3 = high_resolution_clock::now();
    auto result = Astar(start, goal);
    auto t4 = high_resolution_clock::now();
    auto astar_time = duration_cast<nanoseconds>(t4 - t3).count();

    cout << "\n=== A* ===\n";
    cout << "Shortest distance = " << result.second << "\nPath: ";
    for(int x: result.first) cout << x << " ";
    cout << "\nExecution time: " << astar_time << " ns\n";

    //Comparison
    cout << "\n=== Comparison ===\n";
    if(dist[goal] < result.second) {
        cout << "Dijkstra found a shorter path.\n";
    } else if(result.second < dist[goal]) {
        cout << "A* found a shorter path.\n";
    } else {
        cout << "Both algorithms found the same optimal path.\n";
    }

    if(dijkstra_time < astar_time) {
        cout << "Dijkstra ran faster (" << dijkstra_time << " ns vs " << astar_time << " ns).\n";
    } else if(astar_time < dijkstra_time) {
        cout << "A* ran faster (" << astar_time << " ns vs " << dijkstra_time << " ns).\n";
    } else {
        cout << "Both algorithms took equal time.\n";
    }

    return 0;
}

