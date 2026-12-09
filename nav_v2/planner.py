"""A* on observed floor only, with reachable frontier fallback."""
import heapq
import math

MOVES=[(x,y,math.hypot(x,y)) for x in (-1,0,1) for y in (-1,0,1) if x or y]
def neighbors(k,free):
    x,y=k
    for i,j,c in MOVES:
        t=(x+i,y+j)
        if t in free and (not i or not j or ((x+i,y) in free and (x,y+j) in free)):
            yield t,c
def line_ok(a,b,free):
    x,y=a
    m,n=b
    N=max(abs(m-x),abs(n-y))
    if not N: return a in free
    prev=a
    for i in range(1,N+1):
        k=(round(x+(m-x)*i/N),round(y+(n-y)*i/N))
        if not any(q==k for q,_ in neighbors(prev,free)): return False
        prev=k
    return True

def simplify(path,free):
    out=path[:1]
    i=0
    while i<len(path)-1:
        j=i+1
        # Limit lookahead work without altering connectivity.
        for k in range(i+2,min(len(path),i+80)):
            if line_ok(path[i],path[k],free): j=k
            else: break
        out.append(path[j])
        i=j
    return out

def plan(start, goal, free, occupied, observed, rejected=frozenset(), edge=7):
    if goal in occupied: return "GOAL_OCCUPIED",[]
    if start not in free: return "WAIT_MAP",[]
    g={start:0.}
    parent={}
    heap=[(math.dist(start,goal),0.,start)]
    end=None
    best=None
    while heap:
        _,cost,k=heapq.heappop(heap)
        if cost!=g[k]: continue
        if k==goal:
            end=k
            break
        if goal not in observed and k not in rejected and math.dist(k,start)>=edge:
            x,y=k
            visible=sum((x+i*edge,y+j*edge) not in observed for i,j,_ in MOVES)
            if visible:
                score=(math.dist(k,goal)+.30*cost-.8*visible,k)
                if best is None or score<best: best=score
        for t,c in neighbors(k,free):
            x,y=t
            margin=sum((x+i,y+j) not in free for i,j,_ in MOVES)
            new=cost+c*(1+.12*margin)
            if new<g.get(t,math.inf):
                parent[t]=k
                g[t]=new
                heapq.heappush(heap,(new+math.dist(t,goal),new,t))
    if end is None and best is not None:
        end=best[1]
    if end is None: return "BLOCKED",[]
    final=end==goal
    route=[end]
    while route[-1]!=start: route.append(parent[route[-1]])
    return ("TRACK" if final else "EXPLORE"),simplify(route[::-1],free)
