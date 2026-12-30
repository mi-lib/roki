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

int main(void)
{
  zRandInit();
  assert_chain_shape_convex_decomp();
  assert_chain_shape_convex_decomp_irregular();
  return EXIT_SUCCESS;
}
