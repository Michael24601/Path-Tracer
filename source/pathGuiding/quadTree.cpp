
#include "pathGuiding/quadTree.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <string>
#include "math/mathUtil.hpp"
#include "core/random.hpp"
#include "math/vector3.hpp"
#include "math/vector2.hpp"
#include "logger.hpp"
#include "bvh/axisAlignedRectangle.hpp"
#include "math/constants.hpp"


namespace pathtracer{


    QuadTree::Node::Node(real flux) : flux{flux}, firstChild{-1} {}


    QuadTree::Node::Node(Node&& other) noexcept
        : firstChild{other.firstChild},
        flux{other.flux.load(std::memory_order_relaxed)} {}


    QuadTree::Node& QuadTree::Node::operator=(Node&& other) noexcept{

        firstChild = other.firstChild;
        flux.store(other.flux.load(std::memory_order_relaxed),
            std::memory_order_relaxed);

        return *this;
    }


    void QuadTree::Node::addFlux(real value){
        // Ensures no NANs are sent here (since I have no control
        // over what the path tracer sends)
        if(!std::isfinite(value)){
            LOG_WARNING("NaN/Inf contribution: " + std::to_string(value));
            return;
        }

        flux.fetch_add(value, std::memory_order_relaxed);
    }


    real QuadTree::Node::getFlux() const{
        return flux.load(std::memory_order_relaxed);
    }


    int QuadTree::Node::childIndex(const Vector2& p) const{
        // Bit operator can be used to get the correct child index
        // based on quadrant it is in.
        return (p.x() >= 0.5 ? 1 : 0) | (p.y() >= 0.5 ? 2 : 0);
    }


    // Takes a point p, which is in local coordinates
    // (local coordinates means each node spans from (0, 0) 
    // to (1, 1)) and checks if it is in quadrant.
    bool QuadTree::Node::inQuadrant(const Vector2& p) const{
        return p.x() >= 0.0 && p.x() <= 1.0 &&
            p.y() >= 0 && p.y() <= 1.0;
    }


    Vector2 QuadTree::Node::transformToChild(
        const Vector2& p,
        int child) const {

        assert((child >= 0 && child < 4) && "Index is wrong");

        switch (child){
            // Bottom left
            case 0:
                return Vector2(2.0 * p.x(),
                    2.0 * p.y());

            // Bottom right
            case 1:
                return Vector2(2.0 * p.x() - 1.0,
                    2.0 * p.y());

            // Top left
            case 2:
                return Vector2(2.0 * p.x(),
                    2.0 * p.y() - 1.0);

            // Top right
            case 3:
                return Vector2(2.0 * p.x() - 1.0,
                    2.0 * p.y() - 1.0);

            default:
                return p;
        }
    }


    Vector2 QuadTree::Node::transformFromChild(
        const Vector2& p,
        int child) const {

        assert(child >= 0 && child < 4);

        switch (child) {
            case 0:
                return Vector2(
                    0.5 * p.x(),
                    0.5 * p.y()
                );

            case 1:
                return Vector2(
                    0.5 * (p.x() + 1.0),
                    0.5 * p.y()
                );

            case 2:
                return Vector2(
                    0.5 * p.x(),
                    0.5 * (p.y() + 1.0)
                );

            case 3:
                return Vector2(
                    0.5 * (p.x() + 1.0),
                    0.5 * (p.y() + 1.0)
                );

            default:
                return p;
        }
    }


    void QuadTree::subdivide(long index){

        if(!nodes[index].isLeaf()){
            return;
        }

        real newFlux = nodes[index].getFlux() / 4.0;
        long firstChild = nodes.size();

        nodes.emplace_back(newFlux);
        nodes.emplace_back(newFlux);
        nodes.emplace_back(newFlux);
        nodes.emplace_back(newFlux);

        nodes[index].firstChild = firstChild;
    }


    void QuadTree::pruneSubtree(long index){
        nodes[index].firstChild = -1;
    }


    void QuadTree::accumulate(long index, const Vector2& p, real contribution){

        if(nodes[index].isLeaf()){
            nodes[index].addFlux(contribution);
            return;
        }

        // Otherwise, check children
        int i = nodes[index].childIndex(p);
        long childIndex = nodes[index].firstChild + i;

        accumulate(childIndex, nodes[index].transformToChild(p, i), contribution);
    }


    void QuadTree::recomputeFlux(long index){

        if(nodes[index].isLeaf()){
            return;
        }

        real total{0.0};

        for(int i = 0; i < 4; i++){
            long childIndex = nodes[index].firstChild + i;
            recomputeFlux(childIndex);
            real childFlux = nodes[childIndex].getFlux();
            total += childFlux;
        }

        nodes[index].flux.store(total);
    }


    void QuadTree::subdivideToDepth(long index, int depth){
        if(depth <= 0) return;

        if(nodes[index].isLeaf()){
            subdivide(index);
        }

        for(int i = 0; i < 4; i++){
            long childIndex = nodes[index].firstChild + i;
            subdivideToDepth(childIndex, depth - 1);
        }
    }


    Vector2 QuadTree::sample(long index) const{

        if(nodes[index].isLeaf()){
            // Just samples the local space uniformly
            return Random::next2D();
        }


        // This should never happen. If it does, we just sample
        // the current node uniformly.
        if(nodes[index].getFlux() <= 0){
            // uniform over the node
            return Random::next2D();
        }

        // Otherwise, we sample a child: we sample a 1D
        // point, then do CDF inversion using flux as pdf.
        real randomNum = Random::next();
        real target = randomNum * nodes[index].getFlux();
        real cumulative = 0.0;
        int selectedChild = -1;

        for(int i = 0; i < 4; i++){

            long childIndex = nodes[index].firstChild + i;         
            cumulative += nodes[childIndex].getFlux();

            if(target <= cumulative){
                selectedChild = i;
                break;
            }
        }

        // If all children have 0 flux, we randomly sample the node
        if(cumulative <= 0.0){
            // uniform over the node
            return Random::next2D();
        }

        Vector2 p = sample(nodes[index].firstChild + selectedChild);

        // We transform to local space of this node before returning
        return nodes[index].transformFromChild(p, selectedChild);
    }


    // Returns the pdf of sampling a specific point p
    // (given in the local space of the current node)
    real QuadTree::pdf(long index, const Vector2& p) const{

        if(nodes[index].isLeaf()){
            // The pdf of sampling a random 2D point
            // in the local space that is from (0, 0) to (1, 1).
            return 1.0;
        }

        // If no flux, fallback is to do uniform sampling on the node
        if(nodes[index].getFlux() <= 0) {
            return 1.0;
        }

        // If this is the case, then we uniformly sample node
        if(nodes[index].getFlux() < EPSILON){
            return 1.0;
        }

        real oneOverFlux = 1.0 / nodes[index].getFlux();
        
        int i = nodes[index].childIndex(p);
        long childIndex = nodes[index].firstChild + i;

        real choicePdf = (nodes[childIndex].getFlux() * oneOverFlux)
            * 4 * pdf(childIndex, nodes[index].transformToChild(p, i));

        return choicePdf;
    }


    // Adapts a node: if it's a leaf with too much flux 
    // subdivides it into 4 children with a quarter of the flux. 
    // Then checks the children.
    // If an internal node has too little flux, prunes its
    // descendants.
    void QuadTree::adaptNode(long index, real threshold){

        if(nodes[index].isLeaf()){

            // Ensures no infinite recursion
            if(nodes[index].getFlux() <= threshold || threshold < EPSILON){
                return;
            }

            subdivide(index);
        }
        // For internal nodes, prunes children
        else if(nodes[index].getFlux() <= threshold){
            pruneSubtree(index);
            return;
        }

        for(int i = 0; i < 4; i++){
            adaptNode(nodes[index].firstChild + i, threshold);
        }
    }


    // Resets the subtree (sets flux to 0)
    void QuadTree::reset(long index){

        nodes[index].flux.store(0.0);

        if(nodes[index].isLeaf()){
            return;
        }

        for(int i = 0; i < 4; i++){
            reset(nodes[index].firstChild + i);
        }
    }


    // Creates a copy of the structure of the tree, with the same flux.
    // Sets the children of newNode.
    void QuadTree::copySubtree(long sourceIndex, QuadTree& destination,
        long destinationIndex) const {


        // The source index is the index of the tree node that needs
        // to be copied in the original tree.
        destination.nodes[destinationIndex].flux.store(
            nodes[sourceIndex].getFlux());

        if(nodes[sourceIndex].isLeaf()){
            return;
        }

        // The first children from the source and the copied tree
        long sourceFirst = nodes[sourceIndex].firstChild;
        long destinationFirst = destination.nodes.size();

        destination.nodes.emplace_back(nodes[sourceFirst].getFlux());
        destination.nodes.emplace_back(nodes[sourceFirst + 1].getFlux());
        destination.nodes.emplace_back(nodes[sourceFirst + 2].getFlux());
        destination.nodes.emplace_back(nodes[sourceFirst + 3].getFlux());

        destination.nodes[destinationIndex].firstChild = destinationFirst;

        copySubtree(sourceFirst, destination, destinationFirst);
        copySubtree(sourceFirst + 1, destination, destinationFirst + 1);
        copySubtree(sourceFirst + 2, destination, destinationFirst + 2);
        copySubtree(sourceFirst + 3, destination, destinationFirst + 3);

    }



    real QuadTree::getFlux(long index, const Vector2& p) const{

        if(nodes[index].isLeaf()){
            return nodes[index].getFlux();
        }

        // Otherwise, check children
        int i = nodes[index].childIndex(p);
        long childIndex = nodes[index].firstChild + i;

        return getFlux(childIndex, nodes[index].transformToChild(p, i));
        
    }


    

    AxisAlignedRectangle QuadTree::boxAt(long index, const Vector2& p) const{

        if (nodes[index].isLeaf()) {
            // Here we just return the box centered at p with 0.5 to either
            // side (size in local coordinates).
            return AxisAlignedRectangle(p - Vector2(0.5), p + Vector2(0.5));
        }

        int i = nodes[index].childIndex(p);
        Vector2 newP = nodes[index].transformToChild(p, i);
        long childIndex = nodes[index].firstChild + i;

        AxisAlignedRectangle box = boxAt(childIndex, newP);

        // Back to local space
        return AxisAlignedRectangle(
            nodes[index].transformFromChild(box.minCorner(), i),
            nodes[index].transformFromChild(box.maxCorner(), i)
        );
    }


    void QuadTree::accumulateBox(long index, const AxisAlignedRectangle& box, 
        real contribution) {

        Vector2 m0 = box.minCorner();
        Vector2 m1 = box.maxCorner();

        if(nodes[index].isLeaf()){

            // We first need to determine the proportion of overlap
            // This is the overlap size
            Vector2 overlap = (m1.min(Vector2(1.0)) 
                - m0.max(Vector2(0.0))).max(Vector2(0.0));

            real overlapArea = overlap.x() * overlap.y();
            real boxArea = (m1.x() - m0.x()) * (m1.y() - m0.y());

            if(boxArea <= 0){
                return;
            }

            real prop = overlapArea / boxArea;

            nodes[index].addFlux(contribution * prop);
            return;
        }

        // Goes into every child the box overlaps
        for(int c = 0; c < 4; c++){
            Vector2 childM0 = nodes[index].transformToChild(m0, c);
            Vector2 childM1 = nodes[index].transformToChild(m1, c);

            // We hit the child if every point in max is larger than the
            // lower bound, otherwise we miss it. Same for min.
            bool hit = Vector2(0.0) <= childM1 && childM0 <= Vector2(1.0);
           
            // If it overlaps this leaf
            if(hit){
                long childIndex = nodes[index].firstChild + c;
                accumulateBox(childIndex, AxisAlignedRectangle(childM0, childM1), 
                    contribution);
            }
        }

    }



    void QuadTree::gatherStatistics(long index, int depth, int& nodeNum, 
        int& leaves, int& maxDepth, int& zeroLeaves, real& minFlux, 
        real& maxFlux, real& leafSum, real& depthSum) const{

        nodeNum++;
        maxDepth = std::max(maxDepth, depth);

        if(nodes[index].isLeaf()){

            real f = nodes[index].getFlux();
            leaves++;
            depthSum += depth;
            leafSum += f;
            minFlux = std::min(minFlux, f);
            maxFlux = std::max(maxFlux, f);

            if(f <= 0) {
                zeroLeaves++;
            }

            return;
        }

        for(int i = 0; i < 4; i++){
            long childIndex = nodes[index].firstChild + i;
            gatherStatistics(childIndex, depth + 1, nodeNum, leaves, maxDepth,
                zeroLeaves, minFlux, maxFlux, leafSum, depthSum);
        }
    }


    void QuadTree::collectCells(long index, const Vector2& min, 
        const Vector2& max, real density, VisualizableData& out) const{

        real flux = nodes[index].getFlux();

        // Same fallback as pdf()
        if(nodes[index].isLeaf() || flux < EPSILON){
            out.push_back({{min.x(), min.y()}, {max.x(), max.y()}, density});
            return;
        }

        Vector2 mid = (min + max) * 0.5;

        for(int i = 0; i < 4; i++){
            Vector2 childMin((i & 1) ? mid.x() : min.x(),
                (i & 2) ? mid.y() : min.y());
            Vector2 childMax((i & 1) ? max.x() : mid.x(),
                (i & 2) ? max.y() : mid.y());

            long childIndex = nodes[index].firstChild + i;
            real childDensity = density 
                * (nodes[childIndex].getFlux() / flux) * 4.0;

            collectCells(childIndex, childMin, childMax, childDensity, out);
        }
    }


    //=========================== PUBLIC FUNCTIONS =============================


    // Initializes a tree with just a root and 0 flux
    QuadTree::QuadTree(int baseDepth) {
        nodes.emplace_back(0.0);
        initialize(baseDepth);
    }


    void QuadTree::initialize(int depth){
        assert(depth >= 0);
        subdivideToDepth(0, depth);
    }


    real QuadTree::getFlux() const{
        return nodes[0].getFlux();
    }


    real QuadTree::getFlux(const Vector3& direction) const{
        Vector2 coord = SquareToSphereUniform::inverse(direction);
        return getFlux(0, coord);
    }


    // Accumulates / adds flux into the appropriate leaf node,
    // given a direction, during training. 
    // Each node represents a range of angles in spherical coordinates.
    void QuadTree::accumulate(const Vector3& direction, real contribution,
        DirectionalFilter filter){

        // First we map the direction to spherical coordinate
        Vector2 coord = SquareToSphereUniform::inverse(direction);

        if(filter == DirectionalFilter::NEAREST){
            // Nothing changes here
            accumulate(0, coord, contribution);
        }
        else if(filter == DirectionalFilter::BOX){
            AxisAlignedRectangle box = boxAt(0, coord);
            // We can clip the box to ensure we don't leave the (0, 1) at root
            box.setMaxCorner(box.maxCorner().min(Vector2(1.0)));
            box.setMinCorner(box.minCorner().max(Vector2(0.0)));
            accumulateBox(0, box, contribution);
        }
        else{
            LOG_WARNING("Unknown filtering selected, defaulting to nearest.");
            accumulate(0, coord, contribution);
        }
    }


    // During the training process, leafs have their fluxes updated.
    // But their parents' fluxes remain stale. After training, this
    // recomputeFlux function is called to update the flux of every
    // internal node.
    // We could have added flux every single time we call accumulate,
    // while going down the tree, but that can add some cost,
    // as it requires using atomic operations a lot (unlike recompute
    // which is called after path tracing).
    void QuadTree::recomputeFlux(){
        recomputeFlux(0);
    }


    // This samples a direction from the tree (only used AFTER training 
    // and recomputing the flux). Used during rendering or while training
    // the next SD tree iteration.
    // Sampling is done hierarchically: each node chooses to visit a
    // child proportional to its flux compared to its own.
    Vector3 QuadTree::sample() const{

        // Samples a random direction by sampling one of the children
        // at each step (and at the leaf samples a point
        // on the leaf).
        Vector2 p = sample(0);
        return SquareToSphereUniform::transform(p);
    }


    // Returns the pdf of having sampled a direction. Again only to be
    // used after training and recomputing the flux.
    // The pdf is in solid angles.
    real QuadTree::pdf(const Vector3& direction) const{

        Vector2 coord = SquareToSphereUniform::inverse(direction);

        // We multiply by 1/4 PI to get the solid angle measure
        // (since unit sphere has 4 PI surface area, and it is
        // transformed to unit sphere).
        real p = pdf(0, coord) * INV_FOUR_PI;
        return p;
    }

    
    // Adaptively subdivides the tree's nodes if they have too much
    // flux, or prune children if they have too little. Used after
    // training, sampling, and pdf, when preparing to copy the tree
    // for the next iteration.
    // During this process, if a node is split, the children each
    // receive a quarter of its flux (information to be used while
    // subdividing, since a node's newly formed children may be
    // subdivided as well).
    // Note that after training a tree, we do not use the refined
    // version in rendering, refinement is for the next ieration
    // (since refining it spreads the flux evenly)
    void QuadTree::adaptTree(){

        // The threshold is 1 percent of total flux
        real threshold = nodes[0].getFlux() * 0.01;
        adaptNode(0, threshold);
    }


    // Finally, before copying the tree to be used in the next iteration,
    // the current tree gets the flux reset to 0. The new tree starts
    // anew with no accumulated flux from previous iterations, but keeps
    // the newly updated structure, and uses the previous tree
    // (before refinement, before reset), in order to sample its paths 
    // and guide them.
    void QuadTree::reset(){
        reset(0);
    }


    // Returns a tree with the same structure and flux
    QuadTree* QuadTree::copyTree(){

        QuadTree* newTree = new QuadTree(0);
        copySubtree(0, *newTree, 0);

        return newTree;
    }


    void QuadTree::gatherStatistics(int& nodes, int& leaves, int& maxDepth,
        int& zeroLeaves, real& minFlux, real& maxFlux, real& leafSum,
        real& depthSum) const{

        gatherStatistics(0, 0, nodes, leaves, maxDepth, zeroLeaves,
            minFlux, maxFlux, leafSum, depthSum);
    }


    VisualizableData QuadTree::getVisualizationData() const{
        VisualizableData data;
        collectCells(0, Vector2(0.0), Vector2(1.0), 1.0, data);
        return data;
    }


}


