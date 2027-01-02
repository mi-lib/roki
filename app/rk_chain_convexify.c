/* rk_chain_convexify
 *
 * 2023. 6. 2. Originally developed by Kenta Imanishi.
 * 2023. 6. 4. Modified by Tom Sugihara.
 * 2026.12.30. Last updated by Tom Sugihara.
 */

#include <roki/roki.h>

enum{
  RCC_SRCFILE = 0,
  RCC_OUTPUTFILE,
  RCC_DECOMP,
  RCC_VERBOSE,
  RCC_HELP,
  RCC_INVALID
};
zOption option[] = {
  { "s", "source", "<.ztk file>", "original kinematic chain model file",    NULL, false },
  { "o", "output", "<.ztk file>", "convexified kinematic chain model file", NULL, false },
  { "decomp", NULL, "<tolerance>", "decompose non-convex polyhedra into convex ones instead of making convex hulls of links (0: exact, 0.05: standard)", NULL, false },
  { "v", "verbose", NULL,         "output messages", NULL, false },
  { "help",  NULL, NULL,          "show this message", NULL, false },
  { NULL, NULL, NULL, NULL, NULL, false },
};

void rcc_usage(void)
{
  eprintf( "Usage: rk_chain_convexify [options] <source .ztk file> [output .ztk file]\n" );
  zOptionHelp( option );
  exit( 0 );
}

bool rcc_read_tolerance(double *tol)
{
  char *endptr;

  if( !option[RCC_DECOMP].arg ){
    ZRUNERROR( "tolerance of convex decomposition unspecified" );
    return false;
  }
  *tol = strtod( option[RCC_DECOMP].arg, &endptr );
  if( endptr == option[RCC_DECOMP].arg || *endptr != '\0' ){
    ZRUNERROR( "invalid tolerance of convex decomposition: %s", option[RCC_DECOMP].arg );
    return false;
  }
  return true;
}

bool rcc_read_command_arg(rkChain *chain, double *tol, int argc, char *argv[])
{
  zStrAddrList arglist;
  char *srcfile, *outputfile;

  if( argc <= 1 ) rcc_usage();
  zOptionRead( option, argv, &arglist );
  if( option[RCC_HELP].flag ) rcc_usage();
  zStrListGetPtr( &arglist, 2, &srcfile, &outputfile );
  zStrAddrListDestroy( &arglist );
  if( srcfile ){
    option[RCC_SRCFILE].flag = true;
    option[RCC_SRCFILE].arg  = srcfile;
  }
  if( outputfile ){
    option[RCC_OUTPUTFILE].flag = true;
    option[RCC_OUTPUTFILE].arg  = outputfile;
  }
  if( option[RCC_DECOMP].flag && !rcc_read_tolerance( tol ) ) return false;
  if( !option[RCC_SRCFILE].arg ){
    ZRUNERROR( "source kinematic chain model unspecified" );
    rcc_usage();
  }
  return rkChainReadZTK( chain, option[RCC_SRCFILE].arg ) ? true : false;
}

/* remove textures, which are not referred to by any convex hulls. */
void rcc_remove_texture(rkChain *chain)
{
  int i;

  if( !rkChainShape(chain) ) return;
  for( i=0; i<zMultiShape3DTextureNum(rkChainShape(chain)); i++ )
    zTextureDestroy( zMultiShape3DTexture(rkChainShape(chain),i) );
  zArrayFree( zMultiShape3DTextureArray(rkChainShape(chain)) );
}

bool rcc_convexify(rkChain *chain, double tol)
{
  if( option[RCC_DECOMP].flag ) return rkChainShapeConvexDecomp( chain, tol );
  if( !rkChainShapeConvexify( chain ) ) return false;
  rcc_remove_texture( chain );
  return true;
}

/* convexify shapes of a chain, and show the numbers of shapes of links before and after that. */
bool rcc_convexify_verbose(rkChain *chain, double tol)
{
  int *num, i;
  bool ret;

  if( !( num = zAlloc( int, rkChainLinkNum(chain) ) ) ){
    ZALLOCERROR();
    return false;
  }
  for( i=0; i<rkChainLinkNum(chain); i++ )
    num[i] = zListSize( rkChainLinkShapeList(chain,i) );
  if( ( ret = rcc_convexify( chain, tol ) ) ){
    eprintf( "number of shapes of links:\n" );
    for( i=0; i<rkChainLinkNum(chain); i++ )
      if( num[i] > 0 || !zListIsEmpty( rkChainLinkShapeList(chain,i) ) )
        eprintf( " %s: %d -> %d\n", rkChainLinkName(chain,i), num[i], zListSize( rkChainLinkShapeList(chain,i) ) );
  }
  free( num );
  return ret;
}

bool rcc_output(rkChain *chain)
{
  char outputfile_default[BUFSIZ];

  if( !option[RCC_OUTPUTFILE].arg ){
    zStrCopy( outputfile_default, option[RCC_SRCFILE].arg, BUFSIZ );
    zGetBasenameDRC( outputfile_default );
    zStrCat( outputfile_default, option[RCC_DECOMP].flag ? "_decomp.ztk" : "_convex.ztk", BUFSIZ );
    option[RCC_OUTPUTFILE].arg = outputfile_default;
  }
  if( !rkChainWriteZTK( chain, option[RCC_OUTPUTFILE].arg ) ) return false;
  if( option[RCC_VERBOSE].flag ) eprintf( "output result to %s.\n", option[RCC_OUTPUTFILE].arg );
  return true;
}

int main(int argc, char *argv[])
{
  rkChain chain;
  double tol = 0;
  bool ret;

  if( !rcc_read_command_arg( &chain, &tol, argc, argv + 1 ) )
    return EXIT_FAILURE;
  ret = ( option[RCC_VERBOSE].flag ? rcc_convexify_verbose( &chain, tol ) : rcc_convexify( &chain, tol ) ) &&
        rcc_output( &chain );
  rkChainDestroy( &chain );
  return ret ? EXIT_SUCCESS : EXIT_FAILURE;
}
