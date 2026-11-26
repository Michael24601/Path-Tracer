
#include "pathGuiding/kdTree.hpp"
#include <cassert>
#include "math/vector3.hpp"
#include "pathGuiding/quadTree.hpp"
#include "bvh/axisAlignedBox.hpp"
#include "core/random.hpp"
#include "logger.hpp"
#include <limits>
#include <algorithm>
#include "image/imageIo.hpp"
#include <iomanip>
#include <filesystem>


namespace pathtracer{
    

    KdTree::Node::Node(real weight) : sampleWeight{weight}, firstChild{-1}, 
        dTree{nullptr} {}


    KdTree::Node::~Node(){
        if(dTree){
            delete dTree;
        }
    }


    KdTree::Node::Node(Node&& other) noexcept
        : sampleWeight{other.sampleWeight.load()},
        firstChild{other.firstChild},
        dTree{other.dTree} {

        other.dTree = nullptr;
    }
    

    KdTree::Node& KdTree::Node::operator=(Node&& other) noexcept {

        if(this != &other){

            delete dTree;

            sampleWeight.store(other.sampleWeight.load());
            firstChild = other.firstChild;
            dTree = other.dTree;

            other.dTree = nullptr;
        }

        return *this;
    }


    bool KdTree::Node::inCell(const Vector3& p) const {
        return p.x() >= 0.0 && p.x() <= 1.0 &&
            p.y() >= 0 && p.y() <= 1.0 && 
            p.z() >= 0 && p.z() <= 1.0;
    }


    int KdTree::Node::childIndex(const Vector3& p, int depth) const{
        return p[depth % 3] >= 0.5 ? 1 : 0;
    }


    // Prunes the descendants of a node
    void KdTree::pruneSubtree(long index){
        
        if(nodes[index].isLeaf()){
            delete nodes[index].dTree;
            nodes[index].dTree = nullptr;
            return;
        }

        long firstChild = nodes[index].firstChild;

        pruneSubtree(firstChild);
        pruneSubtree(firstChild + 1);

        // Once we have deleted and cleared all descendants recursively,
        // we can set this tree to be a new leaf.
        nodes[index].firstChild = -1;
        nodes[index].setDTree(new QuadTree(3));
    }

    
    void KdTree::Node::setDTree(QuadTree* tree){
        dTree = tree;
    }


    // Transform a point in the local coordinate space of
    // this node to one of its children.
    Vector3 KdTree::Node::transformToChild(const Vector3& p, int child, 
        int depth) const {

        int axis = depth % 3;

        Vector3 res = p;

        if (child == 0) {
            // Smaller side
            res[axis] *= 2.0;
        } else {
            // Larger side
            res[axis] = res[axis] * 2.0 - 1.0;
        }

        return res;
    }


    // Takes point in child's local space, and transforms to
    // current node's local space.
    Vector3 KdTree::Node::transformFromChild(const Vector3& p, int child, 
        int depth) const {

        assert(child >= 0 && child < 2);

        int axis = depth % 3;

        Vector3 res = p;

        if (child == 0) {
            // Larger side
            res[axis] *= 0.5;
        } else {
            // Smaller side
            res[axis] = res[axis] * 0.5 + 0.5;
        }

        return res;
    }


    // Subdivides the node, and gives each child half its sample count
    // and a copy of its quadTree.
    void KdTree::subdivide(long index){

        if(!nodes[index].isLeaf()){
            return;
        }

        real halfWeight = nodes[index].getSampleWeight() / 2.0;   

        QuadTree* oldTree = nodes[index].dTree;
        QuadTree* secondTree = oldTree->copyTree();

        // We can add the children at the end of the vector for now
        long firstChild = nodes.size();
        nodes.emplace_back(halfWeight);
        nodes.emplace_back(halfWeight);

        nodes[firstChild].setDTree(oldTree);
        nodes[firstChild + 1].setDTree(secondTree);

        // We then update the parent
        nodes[index].firstChild = firstChild;
        nodes[index].dTree = nullptr;
    }


    // This function needs to accumulate a sample. It does that
    // by going down the tree, adding the sample to the leaf
    // it arrives at, and then calling the accumulate function
    // of the dTree.
    void KdTree::accumulate(long index, const Vector3& p, const Vector3& direction, 
        real weight, real contribution, DirectionalFilter dFilter, int depth){

        if(nodes[index].isLeaf()){
            nodes[index].addSample(weight);
            nodes[index].dTree->accumulate(direction, contribution, dFilter);
            return;
        }

        // Goes into child that actually contains the point
        int child = nodes[index].childIndex(p, depth);
        Vector3 newP = nodes[index].transformToChild(p, child, depth);

        long childIndex = nodes[index].firstChild + child;

        accumulate(childIndex, newP, direction, weight, contribution, 
            dFilter, depth + 1);
    }


    // Recomputes the sample count of the parent using the childrens'
    // but first recomputes children's since they may be stale too. 
    void KdTree::recomputeSampleWeight(long index){

        if(nodes[index].isLeaf()){
            // We also recompute the dTree flux
            nodes[index].dTree->recomputeFlux();
            return;
        }

        real total{0.0};

        recomputeSampleWeight(nodes[index].firstChild);
        recomputeSampleWeight(nodes[index].firstChild + 1);

        total += nodes[nodes[index].firstChild].getSampleWeight()
            + nodes[nodes[index].firstChild + 1].getSampleWeight();

        nodes[index].sampleWeight.store(total);
    }


    // Finds dTree in elaf associated with point p
    QuadTree* KdTree::getDTree(long index, const Vector3& p, int depth) const {

        if(nodes[index].isLeaf()){
            // Just samples the tree
            return nodes[index].dTree;
        }

        int child = nodes[index].childIndex(p, depth);
        Vector3 newP = nodes[index].transformToChild(p, child, depth);

        long childIndex = nodes[index].firstChild + child;

        return getDTree(childIndex, newP, depth + 1);
    }


    void KdTree::adaptNode(long index){

        if(nodes[index].isLeaf()){

            if(nodes[index].getSampleWeight() <= m_threshold || m_threshold == 0){
                // Adapt the dTree even if this node is not subdivided.
                nodes[index].dTree->adaptTree();
                return;
            }

            subdivide(index);
        }

        // Kd tree does not prune children if below the threshold,
        // unlike quadtree.

        // Note that if we do prune, we get empty spaces in vector, but that
        // is temporary and is resolved when the tree is copied.
        
        // If the internal node here is below the threshold, we know
        // children won't be, so no need to check them. But we recurse
        // anyway since we want to call dTree->adaptTree() on every leaf.
        long firstChild = nodes[index].firstChild;

        adaptNode(firstChild);
        adaptNode(firstChild + 1);
    }


    // Resets the subtree (sets sample count to 0)
    // And resets all dTrees in it.
    void KdTree::reset(long index){

        nodes[index].sampleWeight.store(0.0);

        if(nodes[index].isLeaf()){
            // We also reset the dTree
            nodes[index].dTree->reset();
            return;
        }

        reset(nodes[index].firstChild);
        reset(nodes[index].firstChild + 1);
    }


    // Creates a copy of the structure of the tree, with the same flux.
    // Sets the children of newNode.
    void KdTree::copySubtree(long sourceIndex, KdTree& destination,
        long destinationIndex) const{

        // The source index is the index of the tree node that needs
        // to be copied in the original tree.
        destination.nodes[destinationIndex].sampleWeight.store(
            nodes[sourceIndex].getSampleWeight());

        if(nodes[sourceIndex].isLeaf()){
            destination.nodes[destinationIndex].setDTree(
                nodes[sourceIndex].dTree->copyTree());

            return;
        }

        // The first children from the source and the copied tree
        long sourceFirst = nodes[sourceIndex].firstChild;
        long destinationFirst = destination.nodes.size();

        destination.nodes.emplace_back(nodes[sourceFirst].getSampleWeight());
        destination.nodes.emplace_back(nodes[sourceFirst + 1].getSampleWeight());

        destination.nodes[destinationIndex].firstChild = destinationFirst;

        copySubtree(sourceFirst, destination, destinationFirst);
        copySubtree(sourceFirst + 1, destination, destinationFirst + 1);
    }

    
    real KdTree::getSampleWeight(long index, const Vector3& p, int depth) const {

        if(nodes[index].isLeaf()){
            return nodes[index].getSampleWeight();
        }

        int child = nodes[index].childIndex(p, depth);
        Vector3 newP = nodes[index].transformToChild(p, child, depth);

        long childIndex = nodes[index].firstChild + child;

        return getSampleWeight(childIndex, newP, depth + 1);
    }


    Vector3 KdTree::jitter(long index, const Vector3& p, int depth) const {

        if(nodes[index].isLeaf()) {
            // In local coordinates, the jitter is just -0.5 to 0.5.
            return p + Vector3(Random::next() - 0.5,
                Random::next() - 0.5,
                Random::next() - 0.5
            );
        }

        int child = nodes[index].childIndex(p, depth);
        Vector3 newP = nodes[index].transformToChild(p, child, depth);

        long childIndex = nodes[index].firstChild + child;

        Vector3 res = jitter(childIndex, newP, depth + 1);

        // Back to local space
        return nodes[index].transformFromChild(res, child, depth);
    }



    AxisAlignedBox KdTree::boxAt(long index, const Vector3& p, int depth) const{

        if(nodes[index].isLeaf()) {
            // Here we just return the box centered at p with 0.5 to either
            // side (size in local coordinates).
            return AxisAlignedBox(p - Vector3(0.5), p + Vector3(0.5));
        }

        int child = nodes[index].childIndex(p, depth);
        Vector3 newP = nodes[index].transformToChild(p, child, depth);

        long childIndex = nodes[index].firstChild + child;

        AxisAlignedBox box = boxAt(childIndex, newP, depth + 1);

        // Back to local space
        return AxisAlignedBox(
            nodes[index].transformFromChild(box.minCorner(), child, depth),
            nodes[index].transformFromChild(box.maxCorner(), child, depth)
        );
    }


    void KdTree::accumulateBox(long index, const AxisAlignedBox& box, 
        const Vector3& direction, real weight, real contribution, 
        DirectionalFilter dFilter, int depth) {

        Vector3 m0 = box.minCorner();
        Vector3 m1 = box.maxCorner();

        if(nodes[index].isLeaf()){

            // We first need to determine the proportion of overlap
            // This is the overlap size
            Vector3 overlap = (m1.min(Vector3(1.0)) 
                - m0.max(Vector3(0.0))).max(Vector3(0.0));

            real overlapVolume = overlap.x() * overlap.y() * overlap.z();
            real boxVolume = (m1.x() - m0.x()) * (m1.y() - m0.y()) 
                * (m1.z() - m0.z());

            if(boxVolume <= 0){
                return;
            }

            real prop = overlapVolume / boxVolume;

            nodes[index].addSample(weight * prop);
            nodes[index].dTree->accumulate(direction, contribution * prop, dFilter);
            return;
        }

        // Goes into every child the box overlaps
        for(int c = 0; c < 2; c++){
            Vector3 childM0 = nodes[index].transformToChild(m0, c, depth);
            Vector3 childM1 = nodes[index].transformToChild(m1, c, depth);

            // We hit the child if every point in max is larger than the
            // lower bound, otherwise we miss it. Same for min.
            bool hit = Vector3(0.0) <= childM1 && childM0 <= Vector3(1.0);
           
            // If it overlaps this leaf
            if(hit){
                
                long childIndex = nodes[index].firstChild + c;

                accumulateBox(childIndex, AxisAlignedBox(childM0, childM1), 
                    direction, weight, contribution, dFilter, depth + 1);
            }
        }

    }


    void KdTree::gatherStatistics(long index, int depth, int& kdNodes, 
        int& kdLeaves, int& kdMaxDepth, real& minWeight, real& maxWeight, 
        real& weightSum, int& qNodes, int& qLeaves, int& qMaxDepth, 
        int& qZeroLeaves, real& qMinFlux, real& qMaxFlux, real& qLeafSum,
        real& qDepthSum) const{

        kdNodes++;
        kdMaxDepth = std::max(kdMaxDepth, depth);

        if(nodes[index].isLeaf()){
            real w = nodes[index].getSampleWeight();
            kdLeaves++;
            weightSum += w;
            minWeight = std::min(minWeight, w);
            maxWeight = std::max(maxWeight, w);

            nodes[index].dTree->gatherStatistics(qNodes, qLeaves, qMaxDepth, 
                qZeroLeaves, qMinFlux, qMaxFlux, qLeafSum, qDepthSum);

            return;
        }

        for(int i = 0; i < 2; i++){

            long childIndex = nodes[index].firstChild + i;
            gatherStatistics(childIndex, depth + 1, kdNodes, kdLeaves, kdMaxDepth,
                minWeight, maxWeight, weightSum, qNodes, qLeaves, qMaxDepth,
                qZeroLeaves, qMinFlux, qMaxFlux, qLeafSum, qDepthSum);
        }
    }


    
    void KdTree::collectCells(long index, const Vector3& min, 
        const Vector3& max, int depth, VisualizableData& out) const{

        if(nodes[index].isLeaf()){
            out.push_back({{min.x(), min.y(), min.z()},
                {max.x(), max.y(), max.z()}, nodes[index].dTree->getFlux()});

            return;
        }

        int axis = depth % 3;
        real mid = 0.5 * (min[axis] + max[axis]);

        Vector3 lowerMax = max;
        lowerMax[axis] = mid;
        collectCells(nodes[index].firstChild, min, lowerMax, depth + 1, out);

        Vector3 upperMin = min;
        upperMin[axis] = mid;
        collectCells(nodes[index].firstChild + 1, upperMin, max, depth + 1, out);
    }


    //=========================== PUBLIC FUNCTIONS =============================



    // Initializes a tree with just a root and 0 flux
    KdTree::KdTree(int threshold) : m_threshold{threshold} {
        // Initializes it with depth 3 by default
        nodes.emplace_back(0.0);
        nodes[0].setDTree(new QuadTree(3));
    }


    KdTree::~KdTree() = default;


    void KdTree::setThreshold(int threshold){
        m_threshold = threshold;
    }


    // Accumulates / adds flux into the appropriate leaf node,
    // given a position and direction, during training.
    void KdTree::accumulate(const Vector3& p, const Vector3& d,
        real weight, real contribution, SpatialFilter filter,
        DirectionalFilter dFilter){

        if(filter == SpatialFilter::NEAREST){
            // This does nothing new
            accumulate(0, p, d, weight, contribution, dFilter, 0);
        }
        else if (filter == SpatialFilter::STOCHASTIC){
            // We first jitter and add it to random neighbor
            Vector3 newP = jitter(0, p, 0);
            // We clamp it to ensure it does not leave the scene
            newP = newP.max(Vector3(0.0)).min(Vector3(1.0));
            accumulate(0, newP, d, weight, contribution, dFilter, 0);    
        }
        else if (filter == SpatialFilter::BOX){
            AxisAlignedBox box = boxAt(0, p, 0);
            // We can clip the box to ensure we don't leave the (0, 1) at root
            box.setMaxCorner(box.maxCorner().min(Vector3(1.0)));
            box.setMinCorner(box.minCorner().max(Vector3(0.0)));
            accumulateBox(0, box, d, weight, contribution, dFilter, 0);
        }
        else{       
            LOG_WARNING("Unknown filtering selected, defaulting to nearest.");
            accumulate(0, p, d, weight, contribution, dFilter, 0);
        }
    }


    // Accumulates / adds samples and flux into the appropriate leaf node,
    // given a direction, during training.
    // Assumes p is normalized to be in a hypercube (0, 0, 0) to (1, 1, 1).
    const QuadTree* KdTree::getDTree(const Vector3& p) const{
        const QuadTree* tree = getDTree(0, p, 0);
        return tree;
    }


    // During the training process, leafs have their fluxes updated.
    // But their parents' fluxes remain stale. After training, this
    // recomputeFlux function is called to update the flux of every
    // internal node.
    void KdTree::recomputeSampleWeight(){
        recomputeSampleWeight(0);
    }


    // Adaptively subdivides the tree's nodes if they have too much
    // flux, or prune children if they have too little. Used after
    // training, sampling, and pdf, when preparing to copy the tree
    // for the next iteration.
    // During this process, if a node is split, the children each
    // receive a quarter of its flux (information to be used while
    // subdividing, since a node's newly formed children may be
    // subdivided as well).
    void KdTree::adaptTree(){
        adaptNode(0);
    }


    // Finally, before copying the tree to be used in the next iteration,
    // the current tree has the flux reset to 0. The new tree starts
    // anew with no accumulated flux from previous iterations, but keeps
    // the newly updated structure, and uses the previous tree
    // (after refinement, before reset), in order to sample its paths 
    // and guide them.
    void KdTree::reset(){
        reset(0);
    }


    // Returns a tree with the same structure and sample count and
    // dTrees, but all copied.
    KdTree* KdTree::copyTree(){
        
        KdTree* result = new KdTree(m_threshold);

        // The root of the copied tree already exists, so no need
        // to emplace it back.
        copySubtree(0, *result, 0);

        return result;
    }
    

    real KdTree::getSampleWeight(const Vector3& p) const{
        return getSampleWeight(0, p, 0);
    }


    void KdTree::printStatistics() const{

        int kdNodes = 0, kdLeaves = 0, kdMaxDepth = 0;
        real minWeight = std::numeric_limits<real>::max();
        real maxWeight = 0.0, weightSum = 0.0;

        int qNodes = 0, qLeaves = 0, qMaxDepth = 0, qZeroLeaves = 0;
        real qMinFlux = std::numeric_limits<real>::max();
        real qMaxFlux = 0.0, qLeafSum = 0.0;
        real qDepthSum = 0.0;

        gatherStatistics(0, 0, kdNodes, kdLeaves, kdMaxDepth, minWeight,
            maxWeight, weightSum, qNodes, qLeaves, qMaxDepth, qZeroLeaves,
            qMinFlux, qMaxFlux, qLeafSum, qDepthSum);

        if(kdLeaves == 0) minWeight = 0.0;
        if(qLeaves == 0) qMinFlux = 0.0;

        real avgWeight = kdLeaves > 0 ? weightSum / kdLeaves : 0.0;
        real avgQDepth = qLeaves > 0 ? qDepthSum / qLeaves : 0.0;
        real avgQFlux = qLeaves > 0 ? qLeafSum / qLeaves : 0.0;
        real avgQPerLeaf = kdLeaves > 0 ? (double) qNodes / kdLeaves : 0.0;

        LOG_DEBUG("KdTree node count: " + std::to_string(kdNodes));
        LOG_DEBUG("KdTree leaf count: " + std::to_string(kdLeaves));
        LOG_DEBUG("KdTree maximum depth: " + std::to_string(kdMaxDepth));
        LOG_DEBUG("KdTree root sample weight: " + std::to_string(getSampleWeight(0)));
        LOG_DEBUG("KdTree leaf weight sum: " + std::to_string(weightSum));
        LOG_DEBUG("KdTree leaf weight minimum: " + std::to_string(minWeight));
        LOG_DEBUG("KdTree leaf weight average: " + std::to_string(avgWeight));
        LOG_DEBUG("KdTree leaf weight maximum: " + std::to_string(maxWeight));
        LOG_DEBUG("DTree total node count: " + std::to_string(qNodes));
        LOG_DEBUG("DTree average node count per tree: " + std::to_string(avgQPerLeaf));
        LOG_DEBUG("DTree total leaf count: " + std::to_string(qLeaves));
        LOG_DEBUG("DTree maximum depth: " + std::to_string(qMaxDepth));
        LOG_DEBUG("DTree average leaf depth: " + std::to_string(avgQDepth));
        LOG_DEBUG("DTree leaf flux sum: " + std::to_string(qLeafSum));
        LOG_DEBUG("DTree leaf flux minimum: " + std::to_string(qMinFlux));
        LOG_DEBUG("DTree leaf flux average: " + std::to_string(avgQFlux));
        LOG_DEBUG("DTree leaf flux maximum: " + std::to_string(qMaxFlux));
        LOG_DEBUG("DTree zero flux leaf count: " + std::to_string(qZeroLeaves));
    }

    
    VisualizableData KdTree::getVisualizationData() const{
        VisualizableData data;
        collectCells(0, Vector3(0.0), Vector3(1.0), 0, data);
        return data;
    }

}