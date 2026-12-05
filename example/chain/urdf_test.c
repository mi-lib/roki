#include <roki/roki.h>

int main(int argc, char *argv[])
{
  rkChain chain;
  char filename[BUFSIZ];

  if( argc < 2 ) return EXIT_FAILURE;
  if( !zReplaceSuffix( argv[1], ZEDA_ZTK_SUFFIX, filename, BUFSIZ ) ) return EXIT_FAILURE;
  if( !rkChainReadURDF( &chain, argv[1] ) ) return EXIT_FAILURE;
  rkChainWriteZTK( &chain, filename );
  rkChainDestroy( &chain );
  return EXIT_SUCCESS;
}
