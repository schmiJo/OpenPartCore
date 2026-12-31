//! What an app saves when someone clicks a face, an edge or a corner: a reference that picks it and, as far as the model
//! allows, only it. A face is picked by its key, from `face_keys`. These are the edges and corners, worked out from
//! those keys, so that all three follow the model the same way.

use crate::keys::Keys;
use crate::{EdgeSelect, Expr, FaceKey, FaceRef, VertexRef};
use coreshape::math::Vec3;
use coreshape::topo::Body;
use std::collections::{BTreeSet, HashMap, HashSet};

/// Rounded to a nanometre, as places are written for an app to keep.
fn rounded(p: Vec3) -> [Expr; 3] {
    [p.x, p.y, p.z].map(|x| Expr::number((x * 1e6).round() / 1e6))
}

/// A selection of the edges near a place: the last resort, where nothing about the model tells an edge from another.
fn near(p: Vec3) -> EdgeSelect {
    EdgeSelect::Near { point: rounded(p), tolerance: Expr::number(1e-3) }
}

/// The edges between two faces, as a selection. Plain names make the simpler selection, which reads the same.
fn between(a: &FaceKey, b: &FaceKey) -> EdgeSelect {
    if a.is_plain() && b.is_plain() {
        EdgeSelect::Between(a.face, b.face)
    } else {
        EdgeSelect::BetweenKeys(a.clone(), b.clone())
    }
}

/// The number of one of a set of things, a new one for one that has none.
fn number<T: Eq + std::hash::Hash>(numbers: &mut HashMap<T, usize>, x: T) -> usize {
    let next = numbers.len();
    *numbers.entry(x).or_insert(next)
}

/// For each edge, a selection that picks it, and the rest of its chain: the other half of a whole rim, say, which is
/// the same edge to someone looking at the part. `keys` are the body's face keys, as `face_keys` gives them.
///
/// Two faces that meet once are picked by the two faces. Where they meet more than once, each place is told apart by
/// a face at its ends that the others don't reach. Where nothing tells them apart, as for the two cuts a slot makes in
/// one side of a tube, it's by where it is: its order along the way the places are most spread out, in the first face's
/// own coordinates, which move with the part. That only goes wrong if a dimension moves them past each other.
pub fn edge_picks(body: &Body, keys: &[FaceKey]) -> Vec<EdgeSelect> {
    let lookup = Keys::default();
    picks_of_edges(body, &lookup, keys, &Meets::of(body, &lookup, keys), 0..body.edges.len())
}

/// Along which chains the faces with each pair of names, and with each pair of keys, meet.
pub(crate) struct Meets {
    /// Each face's name and key as numbers, since every edge there is gets looked at by the two of them.
    name_of: Vec<usize>,
    key_of: Vec<usize>,
    named: HashMap<Vec<usize>, BTreeSet<usize>>,
    keyed: HashMap<Vec<usize>, BTreeSet<usize>>,
}

/// The faces an edge is between by those numbers, whichever comes first.
fn around(uses: &[(usize, usize, usize, bool)], of: &[usize]) -> Vec<usize> {
    let mut list: Vec<usize> = uses.iter().map(|u| of[u.0]).collect();
    list.sort_unstable();
    list
}

impl Meets {
    /// `lookup` is the body's, and `keys` its face keys.
    pub(crate) fn of(body: &Body, lookup: &Keys, keys: &[FaceKey]) -> Meets {
        let (chains, uses) = (lookup.chains(body), lookup.uses(body));
        let mut numbers: HashMap<String, usize> = HashMap::new();
        let name_of: Vec<usize> = body.faces.iter().map(|f| number(&mut numbers, FaceRef::from_tag(f.tag).name())).collect();
        let mut numbers: HashMap<&FaceKey, usize> = HashMap::new();
        let key_of: Vec<usize> = keys.iter().map(|k| number(&mut numbers, k)).collect();
        let mut keyed: HashMap<Vec<usize>, BTreeSet<usize>> = HashMap::new();
        let mut named: HashMap<Vec<usize>, BTreeSet<usize>> = HashMap::new();
        for (e, list) in uses.iter().enumerate() {
            if list.len() == 2 {
                keyed.entry(around(list, &key_of)).or_default().insert(chains.of[e]);
            }
            named.entry(around(list, &name_of)).or_default().insert(chains.of[e]);
        }
        Meets { name_of, key_of, named, keyed }
    }
}

/// The same for only the edges `asked` for, in that order. The rest is the body's: see `Meets::of`.
pub(crate) fn picks_of_edges(body: &Body, lookup: &Keys, keys: &[FaceKey], meets: &Meets, asked: impl IntoIterator<Item = usize>) -> Vec<EdgeSelect> {
    let (chains, uses) = (lookup.chains(body), lookup.uses(body));
    // What's at a chain's ends, by name, what it replaced and which copy.
    let ends = |c: usize| -> HashSet<&FaceKey> { chains.ends[c].iter().map(|&f| lookup.base(body, f)).collect() };
    asked
        .into_iter()
        .map(|e| {
            // A sheet's boundary edge has one face, so it's picked by where it is.
            if uses[e].len() < 2 {
                return near(body.edge_midpoint(e));
            }
            // A name that fits only this chain is all it takes.
            let mine = chains.of[e];
            if meets.named[&around(&uses[e], &meets.name_of)].len() == 1 {
                let mut two = uses[e].iter().map(|u| FaceRef::from_tag(body.faces[u.0].tag)).collect::<Vec<_>>();
                two.sort_by_key(|f| f.name());
                return EdgeSelect::Between(two[0], two[1]);
            }
            let mut pair: Vec<&FaceKey> = uses[e].iter().map(|u| &keys[u.0]).collect();
            pair.sort_by_key(|k| k.text());
            let (a, b) = (pair[0], pair[1]);
            let meet = &meets.keyed[&around(&uses[e], &meets.key_of)];
            let others: Vec<usize> = meet.iter().copied().filter(|&c| c != mine).collect();
            if others.is_empty() {
                return between(a, b);
            }
            // Earlier features first, as what a part started as lasts longer than what was done to it later.
            let beside: Vec<HashSet<&FaceKey>> = others.iter().map(|&c| ends(c)).collect();
            let alone = ends(mine)
                .into_iter()
                .filter(|k| beside.iter().all(|x| !x.contains(k)))
                .min_by_key(|k| (k.face.feature.0, k.text()));
            match alone {
                Some(k) => EdgeSelect::Chain { between: (a.clone(), b.clone()), ends: vec![k.clone()], nth: None },
                None => {
                    // Where it is, among the places these two faces meet, along the way they're most spread out.
                    let mut all = meet.iter().copied().collect::<Vec<_>>();
                    all = lookup.order_chains(body, a, &all);
                    let nth = all.iter().position(|&c| c == mine).map(|n| n as u32);
                    EdgeSelect::Chain { between: (a.clone(), b.clone()), ends: Vec::new(), nth }
                }
            }
        })
        .collect()
}

/// For each vertex, the faces it's on, and where it is if those faces share another vertex too. `keys` are the body's
/// face keys.
pub fn vertex_picks(body: &Body, keys: &[FaceKey]) -> Vec<VertexRef> {
    let mut on: Vec<Vec<String>> = vec![Vec::new(); body.vertices.len()];
    for (f, face) in body.faces.iter().enumerate() {
        for c in face.loops.iter().flatten() {
            let list = &mut on[body.start_vertex(*c)];
            let key = keys[f].text();
            if !list.contains(&key) {
                list.push(key);
            }
        }
    }
    for list in &mut on {
        list.sort();
    }
    (0..body.vertices.len())
        .map(|v| {
            let fits = (0..on.len()).filter(|w| on[*w].iter().all(|k| on[v].contains(k)) && on[v].iter().all(|k| on[*w].contains(k))).count();
            VertexRef::Faces {
                faces: on[v].iter().map(|k| FaceKey::parse(k).expect("a key reads back")).collect(),
                near: (fits > 1).then(|| rounded(body.vertices[v])),
            }
        })
        .collect()
}
