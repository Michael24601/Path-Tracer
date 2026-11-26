
#ifndef PATH_TRACER_QUAD_TREE_HPP
#define PATH_TRACER_QUAD_TREE_HPP

#include <atomic>
#include "config.hpp"
#include "visualizer/visualizable.hpp"


namespace pathtracer{

    class Vector3;
    class Vector2;
    class AxisAlignedRectangle;


    enum class DirectionalFilter{
        NEAREST,
        BOX
    };


    // Quadtree used to represent the flux received from each direction
    // Used in path guiding.
    class QuadTree{

    private:

        struct Node{

            // The children of this node start at this index and live
            // in consecutive cells.
            long firstChild;

            // The flux of the node. It is atomic as multiple threads
            // may write (sum) into it. Other datafields are only
            // read by multiple threads, but since the structure of
            // the tree is not updated during path tracing (when
            // multi-threaded), there is no need to make them atomic.
            std::atomic<real> flux;

            Node(real flux);

            Node(const Node&) = delete;
            Node& operator=(const Node&) = delete;
            Node(Node&& other) noexcept;
            Node& operator=(Node&& other) noexcept;


            bool isLeaf() const{
                return firstChild < 0;
            }

            void addFlux(real value);

            real getFlux() const;            
            
            // Returns the index of the child containing the point
            // (given in node local coordinates).
            int childIndex(const Vector2& p) const;

            // Takes a point p, which is in local coordinates
            // (local coordinates means each node spans from (0, 0) 
            // to (1, 1)) and checks if it is in quadrant.
            bool inQuadrant(const Vector2& p) const;

            // Transform a point in the local coordinate space of
            // this node to one of its children.
            Vector2 transformToChild(const Vector2& p, int child) const;

            // Takes point in child's local space, and transforms to
            // current node's local space.
            Vector2 transformFromChild(const Vector2& p, int child) const;

        };


        // Subdivides the node, and gives each child a quarter
        // of its flux.
        void subdivide(long index);

        // Prunes the descendants of a node
        void pruneSubtree(long index);

        // Adds flux to node if inside its own quadrant, and leaf.
        // Else either return or check children.
        void accumulate(long index, const Vector2& p, real contribution);

        // Recomputes the flux of the parent using the childrens',
        // but first recomputes children's flux since they may
        // be stale too.
        void recomputeFlux(long index);

        // Samples one of the children proportional to its flux,
        // and continues down. When a lead is hit, just samples
        // the local space uniformly and returns a 2D point in
        // local space.
        // Each node then transforms the received point to their
        // own local space.
        Vector2 sample(long index) const;

        // Returns the pdf of sampling a specific point p
        // (given in the local space of the current node)
        real pdf(long index, const Vector2& p) const;

        // Adapts a node: if it's a leaf with too much flux 
        // subdivides it into 4 children with a quarter of the flux. 
        // Then checks the children.
        // If an internal node has too little flux, prunes its
        // descendants.
        void adaptNode(long index, real threshold);


        // Subdivides a node some amount of depth
        void subdivideToDepth(long index, int depth);


        // Resets the subtree (sets flux to 0)
        void reset(long index);

        // Creates a copy of the structure of the tree, with the same flux.
        // Sets the children of newNode.
        void copySubtree(long sourceIndex, QuadTree& destination,
            long destinationIndex) const;


        real getFlux(long index, const Vector2& p) const;


        // Returns the box centered at p of the same size as the leaf
        // it is in.
        AxisAlignedRectangle boxAt(long index, const Vector2& p) const;


        // This function accumulates not in leaf of point p, but in all
        // leafs that intersect the given box.
        // The weight that is accumulated is divided based on overlap
        // proportion.
        void accumulateBox(long index, const AxisAlignedRectangle& box, 
            real contribution);


        void gatherStatistics(long index, int depth, int& nodes, int& leaves, 
            int& maxDepth, int& zeroLeaves, real& minFlux, 
            real& maxFlux, real& leafSum, real& depthSum) const;


        // Visualizes the density at each node. Fills data into out.
        void collectCells(long index, const Vector2& min, const Vector2& max, 
            real density, VisualizableData& out) const;


        std::vector<Node> nodes;


    public:

        // Initializes a tree with just a root and 0 flux
        QuadTree(int baseDepth);

        // Initializes empty tree with some depth
        void initialize(int depth);

        real getFlux() const;

        // Accumulates / adds flux into the appropriate leaf node,
        // given a direction, during training. 
        // Each node represents a range of angles in spherical coordinates.
        void accumulate(const Vector3& direction, real contribution,
            DirectionalFilter filter);

        // During the training process, leafs have their fluxes updated.
        // But their parents' fluxes remain stale. After training, this
        // recomputeFlux function is called to update the flux of every
        // internal node.
        // We could have added flux every single time we call accumulate,
        // while going down the tree, but that can add some cost,
        // as it requires using atomic operations a lot (unlike recompute
        // which is called after path tracing).
        void recomputeFlux();

        // This samples a direction from the tree (only used AFTER training 
        // and recomputing the flux). Used during rendering or while training
        // the next SD tree iteration.
        // Sampling is done hierarchically: each node chooses to visit a
        // child proportional to its flux compared to its own.
        Vector3 sample() const;

        // Returns the pdf of having sampled a direction. Again only to be
        // used after training and recomputing the flux.
        // The pdf is in solid angles.
        real pdf(const Vector3& direction) const;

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
        void adaptTree();

        // Finally, before copying the tree to be used in the next iteration,
        // the current tree gets the flux reset to 0. The new tree starts
        // anew with no accumulated flux from previous iterations, but keeps
        // the newly updated structure, and uses the previous tree
        // (before refinement, before reset), in order to sample its paths 
        // and guide them.
        void reset();

        // Returns a tree with the same structure and flux
        QuadTree* copyTree();


        real getFlux(const Vector3& direction) const;


        void gatherStatistics(int& nodes, int& leaves, int& maxDepth,
            int& zeroLeaves, real& minFlux, real& maxFlux, real& leafSum,
            real& depthSum) const;


        VisualizableData getVisualizationData() const;

    };

}

#endif