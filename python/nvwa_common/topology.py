"""Shortest safe route over user-configured known field zones; no fake venue geometry."""
import heapq

def shortest_route(edges,start,goal):
    """edges: list of dict {from,to,cost,allowed,bidirectional}."""
    graph={}
    for e in edges:
        if not e.get("allowed",False): continue
        cost=float(e["cost"])
        if cost<=0:raise ValueError("cost must be positive")
        graph.setdefault(e["from"],[]).append((cost,e["to"]))
        if e.get("bidirectional",False):
            graph.setdefault(e["to"],[]).append((cost,e["from"]))
    q=[(0.,start,())];best={}
    while q:
        cost,node,path=heapq.heappop(q)
        if node in best:continue
        best[node]=cost;path=path+(node,)
        if node==goal:return list(path),cost
        for w,nxt in graph.get(node,[]):
            if nxt not in best:heapq.heappush(q,(cost+w,nxt,path))
    return None,float("inf")
