/* rk_chain_spherify
 *
 * 2026.12.30. Created by Tom Sugihara.
 */

#include <roki/roki.h>

enum{
  RCS_SRCFILE = 0,
  RCS_OUTPUTFILE,
  RCS_RATIO,
  RCS_TOL,
  RCS_VERBOSE,
  RCS_HELP,
  RCS_INVALID
};
zOption option[] = {
  { "s", "source", "<.ztk file>", "original kinematic chain model file",    NULL, false },
  { "o", "output", "<.ztk file>", "kinematic chain model file with spheres", NULL, false },
  { "ratio", NULL, "<ratio>",     "ratio of volume of each shape to be filled with spheres, larger than 0 and up to 1 (default: 0.9)", NULL, false },
  { "tol", NULL, "<tolerance>",   "tolerance of spheres to stick out as a ratio to half of the longest side of each shape (default: 0.05)", NULL, false },
  { "v", "verbose", NULL,         "output messages", NULL, false },
  { "help",  NULL, NULL,          "show this message", NULL, false },
  { NULL, NULL, NULL, NULL, NULL, false },
};

void rcs_usage(void)
{
  eprintf( "Usage: rk_chain_spherify [options] <source .ztk file> [output .ztk file]\n" );
  zOptionHelp( option );
  exit( 0 );
}

/* read a value of an option. The value is unchanged if the option is not specified. */
bool rcs_read_value(int id, double *val)
{
  char *endptr;

  if( !option[id].flag ) return true;
  if( !option[id].arg ){
    ZRUNERROR( "value of -%s unspecified", option[id].key );
    return false;
  }
  *val = strtod( option[id].arg, &endptr );
  if( endptr == option[id].arg || *endptr != '\0' ){
    ZRUNERROR( "invalid value of -%s: %s", option[id].key, option[id].arg );
    return false;
  }
  return true;
}

bool rcs_read_command_arg(rkChain *chain, double *fillratio, double *tol, int argc, char *argv[])
{
  zStrAddrList arglist;
  char *srcfile, *outputfile;

  if( argc <= 1 ) rcs_usage();
  zOptionRead( option, argv, &arglist );
  if( option[RCS_HELP].flag ) rcs_usage();
  zStrListGetPtr( &arglist, 2, &srcfile, &outputfile );
  zStrAddrListDestroy( &arglist );
  if( srcfile ){
    option[RCS_SRCFILE].flag = true;
    option[RCS_SRCFILE].arg  = srcfile;
  }
  if( outputfile ){
    option[RCS_OUTPUTFILE].flag = true;
    option[RCS_OUTPUTFILE].arg  = outputfile;
  }
  if( !rcs_read_value( RCS_RATIO, fillratio ) || !rcs_read_value( RCS_TOL, tol ) ) return false;
  if( !option[RCS_SRCFILE].arg ){
    ZRUNERROR( "source kinematic chain model unspecified" );
    rcs_usage();
  }
  return rkChainReadZTK( chain, option[RCS_SRCFILE].arg ) ? true : false;
}

/* replace shapes of a chain with spheres, and show the numbers of shapes of links before and after that. */
bool rcs_spherify_verbose(rkChain *chain, double fillratio, double tol)
{
  int *num, i;
  bool ret;

  if( !( num = zAlloc( int, rkChainLinkNum(chain) ) ) ){
    ZALLOCERROR();
    return false;
  }
  for( i=0; i<rkChainLinkNum(chain); i++ )
    num[i] = zListSize( rkChainLinkShapeList(chain,i) );
  if( ( ret = rkChainShapeFillSphere( chain, fillratio, tol ) ) ){
    eprintf( "number of shapes of links:\n" );
    for( i=0; i<rkChainLinkNum(chain); i++ )
      if( num[i] > 0 )
        eprintf( " %s: %d -> %d\n", rkChainLinkName(chain,i), num[i], zListSize( rkChainLinkShapeList(chain,i) ) );
  }
  free( num );
  return ret;
}

bool rcs_output(rkChain *chain)
{
  char outputfile_default[BUFSIZ];

  if( !option[RCS_OUTPUTFILE].arg ){
    zStrCopy( outputfile_default, option[RCS_SRCFILE].arg, BUFSIZ );
    zGetBasenameDRC( outputfile_default );
    zStrCat( outputfile_default, "_sphere.ztk", BUFSIZ );
    option[RCS_OUTPUTFILE].arg = outputfile_default;
  }
  if( !rkChainWriteZTK( chain, option[RCS_OUTPUTFILE].arg ) ) return false;
  if( option[RCS_VERBOSE].flag ) eprintf( "output result to %s.\n", option[RCS_OUTPUTFILE].arg );
  return true;
}

int main(int argc, char *argv[])
{
  rkChain chain;
  double fillratio = ZEO_FILL_SPHERE_RATIO_DEFAULT, tol = ZEO_FILL_SPHERE_TOL_DEFAULT;
  bool ret;

  if( !rcs_read_command_arg( &chain, &fillratio, &tol, argc, argv + 1 ) )
    return EXIT_FAILURE;
  ret = ( option[RCS_VERBOSE].flag ? rcs_spherify_verbose( &chain, fillratio, tol ) : rkChainShapeFillSphere( &chain, fillratio, tol ) ) &&
        rcs_output( &chain );
  rkChainDestroy( &chain );
  return ret ? EXIT_SUCCESS : EXIT_FAILURE;
}
