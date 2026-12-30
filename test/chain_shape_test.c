#include <roki/roki.h>

#define N 10000
#define TOL (1.0e-10)

/* volume of a shape named with a prefix in a link. */
static double link_shape_volume(rkChain *chain, int id, const char *prefix, int *num)
{
  zShape3DListCell *cp;
  double volume = 0;

  *num = 0;
  zListForEach( rkChainLinkShapeList(chain,id), cp )
    if( strncmp( zName(cp->data), prefix, strlen(prefix) ) == 0 && strcmp( zName(cp->data), "lshape_1" ) != 0 ){
      volume += zShape3DVolume( cp->data );
      (*num)++;
    }
  return volume;
}

/* check if all shapes of links are in the array of shapes of a chain. */
static bool check_reference(rkChain *chain)
{
  zShape3DListCell *cp;
  int i, j;

  for( i=0; i<rkChainLinkNum(chain); i++ )
    zListForEach( rkChainLinkShapeList(chain,i), cp ){
      for( j=0; j<zMultiShape3DShapeNum(rkChainShape(chain)); j++ )
        if( cp->data == zMultiShape3DShape(rkChainShape(chain),j) ) break;
      if( j == zMultiShape3DShapeNum(rkChainShape(chain)) ) return false;
    }
  return true;
}

/* check if names of shapes of a chain are not duplicate. */
static bool check_name(rkChain *chain)
{
  int i;

  for( i=0; i<zMultiShape3DShapeNum(rkChainShape(chain)); i++ )
    if( zMultiShape3DFindShape( rkChainShape(chain), zName(zMultiShape3DShape(rkChainShape(chain),i)) ) !=
        zMultiShape3DShape(rkChainShape(chain),i) ) return false;
  return true;
}

/* check if all decomposed shapes are convex and have the optical information of the original one. */
static bool check_part(rkChain *chain)
{
  zShape3D *shape;
  int i;

  for( i=0; i<zMultiShape3DShapeNum(rkChainShape(chain)); i++ ){
    shape = zMultiShape3DShape(rkChainShape(chain),i);
    if( strncmp( zName(shape), "lshape", 6 ) != 0 || strcmp( zName(shape), "lshape_1" ) == 0 ) continue;
    if( !zPH3DIsConvex( zShape3DPH(shape) ) ) return false;
    if( zShape3DOptic(shape) != zMultiShape3DFindOptic( rkChainShape(chain), "red" ) ) return false;
  }
  return true;
}

/* check if shapes not to be decomposed are unchanged. */
static bool check_unchanged(rkChain *chain, rkChain *org)
{
  static const char *name[] = { "box", "lshape_1", "open" };
  zShape3D *shape, *shape_org;
  int i;

  for( i=0; i<3; i++ ){
    shape = zMultiShape3DFindShape( rkChainShape(chain), name[i] );
    shape_org = zMultiShape3DFindShape( rkChainShape(org), name[i] );
    if( !shape || shape->com != shape_org->com ) return false;
    if( shape->com == &zeo_shape3d_ph_com &&
        ( zShape3DVertNum(shape) != zShape3DVertNum(shape_org) || zShape3DFaceNum(shape) != zShape3DFaceNum(shape_org) ) ) return false;
  }
  return true;
}

/* check the order of shapes of the base link, where the decomposed shapes are placed at that of the original one. */
static bool check_order(rkChain *chain)
{
  zShape3DListCell *cp;
  int i = 0, n;

  n = zListSize(rkChainLinkShapeList(chain,0));
  zListForEachRew( rkChainLinkShapeList(chain,0), cp ){
    if( strcmp( zName(cp->data), "box" ) == 0 && i != 0 && i != n-1 ) return false;
    if( strcmp( zName(cp->data), "open" ) == 0 && i != 0 && i != n-1 ) return false;
    i++;
  }
  return true;
}

/* check if links of two chains occupy the same region. */
static bool check_region(rkChain *chain1, rkChain *chain2)
{
  zVec3D p;
  zShape3DListCell *cp;
  bool inside[2];
  int i, j;

  for( i=0; i<N; i++ ){
    zVec3DCreate( &p, zRandF(-0.5,2.5), zRandF(-0.5,2.5), zRandF(-0.5,1.5) );
    for( j=0; j<rkChainLinkNum(chain1); j++ ){
      inside[0] = inside[1] = false;
      zListForEach( rkChainLinkShapeList(chain1,j), cp )
        if( strcmp( zName(cp->data), "open" ) != 0 && zShape3DPointIsInside( cp->data, &p, 0 ) ) inside[0] = true;
      zListForEach( rkChainLinkShapeList(chain2,j), cp )
        if( strcmp( zName(cp->data), "open" ) != 0 && zShape3DPointIsInside( cp->data, &p, 0 ) ) inside[1] = true;
      if( inside[0] != inside[1] ) return false;
    }
  }
  return true;
}

static void assert_chain_shape_convex_decomp(void)
{
  rkChain org, chain, clone, chain_reread;
  const char *filename = "chain_shape_decomp.ztk";
  double volume[2];
  int num[2], shape_num;
  bool result, result_file;

  rkChainReadZTK( &org, "chain_shape.ztk" );
  rkChainReadZTK( &chain, "chain_shape.ztk" );
  zEchoOff();
  result = rkChainShapeConvexDecomp( &chain, 0 );
  zEchoOn();
  volume[0] = link_shape_volume( &chain, 0, "lshape", &num[0] );
  volume[1] = link_shape_volume( &chain, 1, "lshape", &num[1] );
  shape_num = zMultiShape3DShapeNum(rkChainShape(&chain));
  zAssert( rkChainShapeConvexDecomp, result );
  zAssert( rkChainShapeConvexDecomp (number of shapes),
    num[0] >= 2 && num[0] == num[1] && shape_num == num[0] + 3 &&
    zListSize(rkChainLinkShapeList(&chain,0)) == num[0] + 2 && zListSize(rkChainLinkShapeList(&chain,1)) == num[1] + 1 );
  zAssert( rkChainShapeConvexDecomp (volume), zIsTol( volume[0] - 3, TOL ) && zIsTol( volume[1] - 3, TOL ) );
  zAssert( rkChainShapeConvexDecomp (references from links), check_reference( &chain ) );
  zAssert( rkChainShapeConvexDecomp (names), check_name( &chain ) );
  zAssert( rkChainShapeConvexDecomp (convexity and optical information), check_part( &chain ) );
  zAssert( rkChainShapeConvexDecomp (shapes left unchanged), check_unchanged( &chain, &org ) );
  zAssert( rkChainShapeConvexDecomp (order of shapes), check_order( &chain ) );
  zAssert( rkChainShapeConvexDecomp (occupied region), check_region( &chain, &org ) );

  /* the decomposed chain can be cloned, written and read */
  rkChainClone( &chain, &clone );
  zAssert( rkChainShapeConvexDecomp + rkChainClone, check_reference( &clone ) && check_region( &clone, &org ) );
  rkChainWriteZTK( &chain, filename );
  result_file = rkChainReadZTK( &chain_reread, filename ) &&
    zMultiShape3DShapeNum(rkChainShape(&chain_reread)) == shape_num && check_region( &chain_reread, &org );
  remove( filename );
  zAssert( rkChainShapeConvexDecomp + rkChainWriteZTK + rkChainReadZTK, result_file );

  /* nothing is done for the decomposed chain any more */
  zEchoOff();
  result = rkChainShapeConvexDecomp( &chain, 0 );
  zEchoOn();
  zAssert( rkChainShapeConvexDecomp (repeated), result && zMultiShape3DShapeNum(rkChainShape(&chain)) == shape_num && check_reference( &chain ) );

  rkChainDestroy( &org );
  rkChainDestroy( &chain );
  rkChainDestroy( &clone );
  rkChainDestroy( &chain_reread );
}

/* a shape replaced with only one convex polyhedron, and a chain without shapes */
static void assert_chain_shape_convex_decomp_irregular(void)
{
  rkChain chain;
  bool result1, result2;

  rkChainReadZTK( &chain, "chain_shape.ztk" );
  zEchoOff();
  result1 = rkChainShapeConvexDecomp( &chain, 10 ) &&
            zMultiShape3DShapeNum(rkChainShape(&chain)) == 4 &&
            zPH3DIsConvex( zShape3DPH(zMultiShape3DFindShape(rkChainShape(&chain),"lshape")) ) &&
            check_reference( &chain );
  zEchoOn();
  rkChainDestroy( &chain );
  rkChainInit( &chain );
  result2 = rkChainShapeConvexDecomp( &chain, 0 );
  rkChainDestroy( &chain );
  zAssert( rkChainShapeConvexDecomp (convex hull), result1 );
  zAssert( rkChainShapeConvexDecomp (chain without shapes), result2 );
}

/* chain_shape_fixed.ztk consists of the following links.
 *  base (fixed): box
 *  hand (float) without shapes
 *   palm (fixed): lshape (red)
 *    finger (fixed): box (blue)
 *   thumb (revolute): cube without optical information, and box (blue)
 *  free (float) without shapes
 */
#define HAND_VOLUME ( 17.0/3 )
static bool check_hull(rkChain *chain, const char *linkname, double volume, const char *opticname)
{
  zShape3D *shape;
  rkLink *link;

  if( !( link = rkChainFindLink( chain, linkname ) ) || zListSize(rkLinkShapeList(link)) != 1 ) return false;
  shape = zListHead(rkLinkShapeList(link))->data;
  if( shape != zMultiShape3DFindShape( rkChainShape(chain), linkname ) ) return false;
  if( shape->com != &zeo_shape3d_ph_com || !zPH3DIsConvex( zShape3DPH(shape) ) ) return false;
  if( !zIsTol( zShape3DVolume(shape) - volume, TOL ) ) return false;
  return zShape3DOptic(shape) == ( opticname ? zMultiShape3DFindOptic( rkChainShape(chain), opticname ) : NULL );
}

/* check if all vertices of a chain are inside of convex hulls of another. */
static bool check_vert_inside(rkChain *org, rkChain *chain)
{
  zShape3DListCell *cp, *cp2;
  zVec3D v;
  int i, j, k;
  bool inside;

  for( i=0; i<rkChainLinkNum(org); i++ )
    zListForEach( rkChainLinkShapeList(org,i), cp ){
      zShape3DToPH( cp->data );
      for( j=0; j<zShape3DVertNum(cp->data); j++ ){
        zXform3D( rkChainLinkWldFrame(org,i), zShape3DVert(cp->data,j), &v );
        for( inside=false, k=0; k<rkChainLinkNum(chain); k++ )
          zListForEach( rkChainLinkShapeList(chain,k), cp2 ){
            zVec3D tmp;
            zXform3DInv( rkChainLinkWldFrame(chain,k), &v, &tmp );
            if( zShape3DPointIsInside( cp2->data, &tmp, TOL ) ) inside = true;
          }
        if( !inside ) return false;
      }
    }
  return true;
}

static void assert_chain_shape_convexify(void)
{
  rkChain org, chain, clone, chain_reread;
  const char *filename = "chain_shape_convexify.ztk";
  zVec dis;
  bool result, result_file;

  rkChainReadZTK( &org, "chain_shape_fixed.ztk" );
  rkChainReadZTK( &chain, "chain_shape_fixed.ztk" );
  /* the result does not depend on the posture */
  dis = zVecAlloc( rkChainJointSize(&chain) );
  zVecRandUniform( dis, -zPI, zPI );
  rkChainFK( &org, dis );
  rkChainFK( &chain, dis );
  result = rkChainShapeConvexify( &chain );
  zAssert( rkChainShapeConvexify, result && zMultiShape3DShapeNum(rkChainShape(&chain)) == 3 && check_reference( &chain ) && check_name( &chain ) );
  zAssert( rkChainShapeConvexify (non-polyhedral shape), check_hull( &chain, "base", 1, NULL ) );
  /* The convex hull of the L-shape is a pentagonal prism of base area 3.5 and height 1. That of the prism and
   * the finger [0,1]x[0,1]x[1,2] on it has an additional part, whose section changes from the pentagon to the
   * unit square, and the volume of which is ( 3.5 + 2 + 1 )/3, where 2 is the mixed area of them. */
  zAssert( rkChainShapeConvexify (shapes of fixed links), check_hull( &chain, "hand", HAND_VOLUME, "red" ) );
  zAssert( rkChainShapeConvexify (multiple shapes of a link), check_hull( &chain, "thumb", 2, "blue" ) );
  zAssert( rkChainShapeConvexify (links without shapes),
    zListIsEmpty( rkLinkShapeList(rkChainFindLink(&chain,"palm")) ) &&
    zListIsEmpty( rkLinkShapeList(rkChainFindLink(&chain,"finger")) ) &&
    zListIsEmpty( rkLinkShapeList(rkChainFindLink(&chain,"free")) ) );
  zAssert( rkChainShapeConvexify (vertices), check_vert_inside( &org, &chain ) );

  rkChainClone( &chain, &clone );
  zAssert( rkChainShapeConvexify + rkChainClone, check_reference( &clone ) && check_hull( &clone, "hand", HAND_VOLUME, "red" ) );
  rkChainWriteZTK( &chain, filename );
  result_file = rkChainReadZTK( &chain_reread, filename ) &&
    zMultiShape3DShapeNum(rkChainShape(&chain_reread)) == 3 && check_hull( &chain_reread, "hand", HAND_VOLUME, "red" );
  remove( filename );
  zAssert( rkChainShapeConvexify + rkChainWriteZTK + rkChainReadZTK, result_file );

  zVecFree( dis );
  rkChainDestroy( &org );
  rkChainDestroy( &chain );
  rkChainDestroy( &clone );
  rkChainDestroy( &chain_reread );
}

/* chains that have no shape, and that have a shape degenerated onto a line */
static void assert_chain_shape_convexify_irregular(void)
{
  rkChain chain;
  zPH3D *ph;
  zVec3D *vert0;
  int i, num;
  bool result1, result2;

  rkChainInit( &chain );
  result1 = rkChainShapeConvexify( &chain );
  rkChainDestroy( &chain );

  rkChainReadZTK( &chain, "chain_shape_fixed.ztk" );
  num = zMultiShape3DShapeNum(rkChainShape(&chain));
  zMultiShape3DToPH( rkChainShape(&chain) );
  ph = zShape3DPH( zListHead(rkLinkShapeList(rkChainRoot(&chain)))->data );
  for( i=0; i<zPH3DVertNum(ph); i++ )
    zVec3DCreate( zPH3DVert(ph,i), i, 0, 0 );
  vert0 = zPH3DVertBuf(ph);
  zEchoOff();
  result2 = !rkChainShapeConvexify( &chain ) &&
            zMultiShape3DShapeNum(rkChainShape(&chain)) == num &&
            zPH3DVertBuf( zShape3DPH(zListHead(rkLinkShapeList(rkChainRoot(&chain)))->data) ) == vert0 &&
            zListSize(rkLinkShapeList(rkChainFindLink(&chain,"thumb"))) == 2 && check_reference( &chain );
  zEchoOn();
  rkChainDestroy( &chain );
  zAssert( rkChainShapeConvexify (chain without shapes), result1 );
  zAssert( rkChainShapeConvexify (degenerate shape), result2 );
}

int main(void)
{
  zRandInit();
  assert_chain_shape_convex_decomp();
  assert_chain_shape_convex_decomp_irregular();
  assert_chain_shape_convexify();
  assert_chain_shape_convexify_irregular();
  return EXIT_SUCCESS;
}
